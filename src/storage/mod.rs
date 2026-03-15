//! ESP 内部 flash 与分区表访问支持。
//!
//! 该模块位于 `servos` 业务层之外，专门承载与 `esp-hal`、`esp_storage`
//! 以及 ESP 分区表格式相关的实现，避免把平台细节渗透到应用配置逻辑中。

pub mod config;
pub mod flash_partition;
