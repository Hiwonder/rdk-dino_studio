//! 板载 Python SDK 随 X5 镜像提供。按订阅启动独立进程，Rust 构建无需链接厂商库。

use std::io::{BufRead, BufReader, Write};
use std::os::fd::OwnedFd;
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::Duration;

use anyhow::{Context, Result, bail, ensure};
use duck_ipc_proto::MediaFrameHeader;
use serde::Deserialize;

use super::Object;

const NAME: &str = "yolo26s_detect_bayese_640x640_nv12.bin";
const WORKER: &str = include_str!("../../worker/x5_yolo26.py");

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum Reply {
    Ready,
    Objects { objects: Vec<Object> },
    Error { message: String },
}

pub(super) struct Model {
    child: Child,
    channel: BufReader<UnixStream>,
}

/// 优先采用部署者指定的路径，再查找随源码准备的权重和系统模型包。
pub(super) fn model_path(root: &Path) -> Result<PathBuf> {
    if let Some(path) = std::env::var_os("WONDERDUCK_YOLO26_MODEL") {
        let path = PathBuf::from(path);
        ensure!(
            path.is_file(),
            "WONDERDUCK_YOLO26_MODEL 指定的模型不存在：{}",
            path.display()
        );
        return Ok(path);
    }
    let local = root.join("models").join(NAME);
    let system = Path::new("/opt/hobot/model/x5/basic").join(NAME);
    for path in [&local, &system] {
        if path.is_file() {
            return Ok(path.to_owned());
        }
    }
    bail!(
        "缺少 X5 BPU YOLO26 模型 {} 或 {}，请运行 scripts/prepare-x5-yolo26.sh",
        local.display(),
        system.display()
    );
}

impl Model {
    /// 通过专用双向 socket 传帧和结果，让 SDK 的标准输出保留给日志。超时可回收卡住的工作进程。
    pub(super) fn open(root: &Path) -> Result<Self> {
        let path = model_path(root)?;
        let (channel, worker) = UnixStream::pair()?;
        let timeout = Some(Duration::from_secs(15));
        channel.set_read_timeout(timeout)?;
        channel.set_write_timeout(timeout)?;
        let child = Command::new("/usr/bin/python3")
            .args(["-I", "-u", "-c", WORKER])
            .arg(&path)
            .stdin(Stdio::from(OwnedFd::from(worker)))
            .spawn()
            .context("启动 X5 YOLO26 工作进程失败")?;
        let mut model = Self {
            child,
            channel: BufReader::new(channel),
        };
        let ready = model.reply().with_context(|| {
            format!(
                "加载 X5 BPU 模型 {}（需要 hobot_dnn、numpy 和 cv2）",
                path.display()
            )
        })?;
        ensure!(matches!(ready, Reply::Ready), "X5 YOLO26 启动应答无效");
        tracing::info!(backend = "bpu", model = %path.display(), "object detector started");
        Ok(model)
    }

    /// 一次只发送一帧，避免推理积压后将旧坐标送给跟踪器。
    pub(super) fn infer(&mut self, header: &MediaFrameHeader, data: &[u8]) -> Result<Vec<Object>> {
        let channel = self.channel.get_mut();
        serde_json::to_writer(&mut *channel, header)?;
        channel.write_all(b"\n")?;
        channel.write_all(data)?;
        match self.reply()? {
            Reply::Objects { objects } => Ok(objects),
            _ => bail!("X5 YOLO26 推理应答无效"),
        }
    }

    /// 把 SDK 异常带回原有的检测错误事件，便于在 Studio 区分模型和相机问题。
    fn reply(&mut self) -> Result<Reply> {
        let mut line = String::new();
        ensure!(
            self.channel.read_line(&mut line)? > 0,
            "X5 YOLO26 工作进程提前退出，请检查运行日志"
        );
        match serde_json::from_str(&line).context("无效的 X5 YOLO26 工作进程应答")? {
            Reply::Error { message } => bail!("X5 YOLO26: {message}"),
            reply => Ok(reply),
        }
    }
}

impl Drop for Model {
    /// 订阅结束、握手失败和推理超时都需要释放本次占用的 BPU 资源并回收子进程。
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}
