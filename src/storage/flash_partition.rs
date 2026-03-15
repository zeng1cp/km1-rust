//! 按分区名访问 ESP 内部 flash。
//!
//! 这里使用 `esp_storage::FlashStorage` 作为 flash 读写后端，并用
//! `esp_partition_table` 在运行时解析 `0x8000` 的分区表，按名字定位目标分区。

use embedded_storage::nor_flash::NorFlash;
use embedded_storage::{ReadStorage, Storage};
use esp_hal::peripherals::FLASH;
use esp_partition_table::{PartitionEntry, PartitionError, PartitionTable, StorageOpError};
use esp_storage::{FlashStorage, FlashStorageError};

use crate::servos::config::{Storage as ConfigStorage, StorageError as ConfigStorageError};

/// 分区访问层的错误。
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PartitionAccessError {
    /// 分区表解析失败。
    Partition(PartitionError),
    /// 读取分区表或分区数据时，底层 flash 访问失败。
    Flash(FlashStorageError),
    /// 指定名字的分区不存在。
    PartitionNotFound,
    /// 目标分区被标记为加密，不适合交给 `esp_storage` 做原始明文访问。
    EncryptedPartition,
    /// 请求的偏移或长度超出分区边界。
    OutOfBounds,
}

impl From<PartitionError> for PartitionAccessError {
    fn from(value: PartitionError) -> Self {
        Self::Partition(value)
    }
}

impl From<FlashStorageError> for PartitionAccessError {
    fn from(value: FlashStorageError) -> Self {
        Self::Flash(value)
    }
}

impl From<StorageOpError<FlashStorage<'_>>> for PartitionAccessError {
    fn from(value: StorageOpError<FlashStorage<'_>>) -> Self {
        match value {
            StorageOpError::PartitionError(error) => Self::Partition(error),
            StorageOpError::StorageError(error) => Self::Flash(error),
        }
    }
}

/// 按名字绑定到某个分区的 flash 存储适配器。
///
/// 所有读写偏移都以分区起始地址为基准，而不是整片 flash 的绝对地址。
pub struct FlashPartitionStorage<'d> {
    flash: FlashStorage<'d>,
    partition: PartitionEntry,
}

impl<'d> FlashPartitionStorage<'d> {
    /// 读取默认分区表，并按名字打开目标分区。
    ///
    /// 默认会校验分区表 MD5；如果你的分区表不带 MD5，可使用
    /// `new_with_options(..., false)` 关闭校验。
    pub fn new(flash: FLASH<'d>, partition_name: &str) -> Result<Self, PartitionAccessError> {
        Self::new_with_options(flash, partition_name, true)
    }

    /// 读取默认分区表，并按名字打开目标分区。
    pub fn new_with_options(
        flash: FLASH<'d>,
        partition_name: &str,
        verify_md5: bool,
    ) -> Result<Self, PartitionAccessError> {
        let mut flash = FlashStorage::new(flash);
        let partition = find_partition_by_name(&mut flash, partition_name, verify_md5)?;

        if partition.encrypted {
            return Err(PartitionAccessError::EncryptedPartition);
        }

        Ok(Self { flash, partition })
    }

    /// 返回绑定的分区描述。
    pub fn partition(&self) -> &PartitionEntry {
        &self.partition
    }

    /// 返回分区起始偏移。
    pub fn offset(&self) -> u32 {
        self.partition.offset
    }

    /// 返回分区容量，单位为字节。
    pub fn size(&self) -> usize {
        self.partition.size
    }

    /// 擦除整个分区。
    pub fn erase_all(&mut self) -> Result<(), PartitionAccessError> {
        let from = self.partition.offset;
        let to = from + self.partition.size as u32;
        NorFlash::erase(&mut self.flash, from, to)?;
        Ok(())
    }

    fn absolute_range(
        &self,
        offset: u32,
        len: usize,
    ) -> Result<(u32, core::ops::Range<u32>), PartitionAccessError> {
        let end = offset
            .checked_add(len as u32)
            .ok_or(PartitionAccessError::OutOfBounds)?;
        if end > self.partition.size as u32 {
            return Err(PartitionAccessError::OutOfBounds);
        }

        let start = self.partition.offset + offset;
        Ok((start, start..start + len as u32))
    }
}

impl ReadStorage for FlashPartitionStorage<'_> {
    type Error = PartitionAccessError;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        let (abs, _) = self.absolute_range(offset, bytes.len())?;
        ReadStorage::read(&mut self.flash, abs, bytes)?;
        Ok(())
    }

    fn capacity(&self) -> usize {
        self.partition.size
    }
}

impl Storage for FlashPartitionStorage<'_> {
    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        let (abs, _) = self.absolute_range(offset, bytes.len())?;
        Storage::write(&mut self.flash, abs, bytes)?;
        Ok(())
    }
}

impl ConfigStorage for FlashPartitionStorage<'_> {
    fn read(&mut self, offset: usize, buf: &mut [u8]) -> Result<usize, ConfigStorageError> {
        ReadStorage::read(self, offset as u32, buf).map_err(|error| match error {
            PartitionAccessError::OutOfBounds => ConfigStorageError::InvalidLength,
            PartitionAccessError::Partition(_)
            | PartitionAccessError::Flash(_)
            | PartitionAccessError::PartitionNotFound
            | PartitionAccessError::EncryptedPartition => ConfigStorageError::ReadFailed,
        })?;
        Ok(buf.len())
    }

    fn write(&mut self, offset: usize, buf: &[u8]) -> Result<usize, ConfigStorageError> {
        Storage::write(self, offset as u32, buf).map_err(|error| match error {
            PartitionAccessError::OutOfBounds => ConfigStorageError::InvalidLength,
            PartitionAccessError::Partition(_)
            | PartitionAccessError::Flash(_)
            | PartitionAccessError::PartitionNotFound
            | PartitionAccessError::EncryptedPartition => ConfigStorageError::WriteFailed,
        })?;
        Ok(buf.len())
    }

    fn erase(&mut self, offset: usize, len: usize) -> Result<(), ConfigStorageError> {
        if len == 0 {
            return Ok(());
        }

        let (_, range) = self
            .absolute_range(offset as u32, len)
            .map_err(|_| ConfigStorageError::InvalidLength)?;
        let sector_size = FlashStorage::SECTOR_SIZE;
        let erase_start = range.start / sector_size * sector_size;
        let erase_end = range.end.next_multiple_of(sector_size);
        NorFlash::erase(&mut self.flash, erase_start, erase_end)
            .map_err(|_| ConfigStorageError::EraseFailed)
    }
}

fn find_partition_by_name(
    flash: &mut FlashStorage<'_>,
    partition_name: &str,
    verify_md5: bool,
) -> Result<PartitionEntry, PartitionAccessError> {
    let table = PartitionTable::default();
    let mut iter = table.iter_storage(flash, verify_md5);
    let mut matched = None;

    while let Some(entry) = iter.next() {
        let entry = entry?;
        if entry.name() == partition_name {
            matched = Some(entry);
        }
    }

    if verify_md5 && !iter.check_md5().unwrap_or(false) {
        return Err(PartitionError::InvalidMd5.into());
    }

    matched.ok_or(PartitionAccessError::PartitionNotFound)
}
