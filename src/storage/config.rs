//! 面向 `servos::config::ConfigManager` 的 flash 分区适配层。
//!
//! 该模块把“按分区名找到存储区域”和“构造配置持久化管理器”组合起来，
//! 让应用层只需要提供 `FLASH` 外设和分区名。

use esp_hal::peripherals::FLASH;

use crate::servos::config::{ConfigManager, LoadStatus};

use super::flash_partition::{FlashPartitionStorage, PartitionAccessError};

/// 基于命名分区的舵机配置持久化后端。
pub type ServoConfigFlashStorage<'d> = FlashPartitionStorage<'d>;

/// 打开指定分区，并在读取失败时回退到默认配置。
///
/// 该函数适合应用启动路径：即使已有配置损坏，也能先带着默认参数起机，
/// 再由上层决定是否把默认配置重新保存到 flash。
pub fn new_servo_config_manager_with_fallback<'d>(
    flash: FLASH<'d>,
    partition_name: &str,
) -> Result<(ConfigManager<ServoConfigFlashStorage<'d>>, LoadStatus), PartitionAccessError> {
    let storage = FlashPartitionStorage::new(flash, partition_name)?;
    match ConfigManager::new_with_default_fallback(storage) {
        Ok(value) => Ok(value),
        Err(_) => unreachable!("new_with_default_fallback() does not currently fail"),
    }
}
