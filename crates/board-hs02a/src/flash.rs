//! N32L403 internal flash driver: 2x2 KB ping-pong settings pages + read-only factory cal.

use core::ptr;

use cortex_m::asm;
use iron_core::hardware::{FactoryCalRaw, SettingsStorage, StorageError};
use iron_core::settings::PAGE_SIZE;
use n32l403_pac::Flash;

use crate::timers::FlashHeaterGuard;
use crate::watchdog::feed_iwdg;

pub const SETTINGS_PAGE_A_ADDR: u32 = 0x0801_E800;
pub const SETTINGS_PAGE_B_ADDR: u32 = 0x0801_F000;
pub const FACTORY_CAL_PAGE_ADDR: u32 = 0x0801_F800;

const FLASH_KEY1: u32 = 0x4567_0123;
const FLASH_KEY2: u32 = 0xCDEF_89AB;
const FLASH_STS_CLRFLAG: u32 = 0x0000_007C; // PGERR | PVERR | WRPERR | EOP | EVERR
const ERASE_TIMEOUT: u32 = 0x000B_0000;
const PROGRAM_TIMEOUT: u32 = 0x0000_2000;

const SETTINGS_PAGES: [u32; 2] = [SETTINGS_PAGE_A_ADDR, SETTINGS_PAGE_B_ADDR];

const fn is_valid_settings_page(addr: u32) -> bool {
    addr == SETTINGS_PAGE_A_ADDR || addr == SETTINGS_PAGE_B_ADDR
}

const fn is_valid_settings_word_addr(addr: u32) -> bool {
    addr >= SETTINGS_PAGE_A_ADDR && addr < FACTORY_CAL_PAGE_ADDR && addr.is_multiple_of(4)
}

struct FlashUnlockGuard;

impl FlashUnlockGuard {
    #[expect(
        unsafe_code,
        reason = "unlocks N32L403 flash controller for settings page access"
    )]
    fn unlock() -> Self {
        // SAFETY: Caller holds exclusive SettingsStorage and FlashHeaterGuard.
        unsafe {
            let flash = &*Flash::PTR;
            flash.flash_key().write(|w| w.bits(FLASH_KEY1));
            flash.flash_key().write(|w| w.bits(FLASH_KEY2));
        }
        Self
    }
}

impl Drop for FlashUnlockGuard {
    #[expect(
        unsafe_code,
        reason = "unconditionally re-locks N32L403 flash controller on exit"
    )]
    fn drop(&mut self) {
        // SAFETY: Setting FLASH_CTRL.LOCK=1 is safe and idempotent on all exit paths.
        unsafe {
            (*Flash::PTR).flash_ctrl().modify(|_, w| w.lock().set_bit());
        }
    }
}

#[derive(Debug, Default)]
pub struct N32FlashStorage;

impl N32FlashStorage {
    pub const fn new() -> Self {
        Self
    }

    fn page_addr(page: usize) -> Result<u32, StorageError> {
        SETTINGS_PAGES
            .get(page)
            .copied()
            .ok_or(StorageError::OutOfBounds)
    }

    #[expect(
        unsafe_code,
        reason = "polls FLASH.STS register and clears status flags"
    )]
    fn wait_ready(timeout: u32) -> Result<(), StorageError> {
        // SAFETY: Reading FLASH.STS has no side effects.
        let flash = unsafe { &*Flash::PTR };
        let mut guard = timeout;
        while flash.flash_sts().read().busy().bit_is_set() {
            if guard == 0 {
                return Err(StorageError::ProgramFailed);
            }
            guard -= 1;
        }
        let sts = flash.flash_sts().read();
        if sts.pgerr().bit_is_set()
            || sts.pverr().bit_is_set()
            || sts.wrperr().bit_is_set()
            || sts.everr().bit_is_set()
        {
            return Err(StorageError::ProgramFailed);
        }
        Ok(())
    }
}

impl SettingsStorage for N32FlashStorage {
    fn page_count(&self) -> usize {
        SETTINGS_PAGES.len()
    }

    fn page_size(&self) -> usize {
        PAGE_SIZE
    }

    #[expect(unsafe_code, reason = "reads memory-mapped settings flash page")]
    fn read_page(&self, page: usize, out: &mut [u8]) -> Result<(), StorageError> {
        let base = Self::page_addr(page)?;
        if out.len() < PAGE_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        // SAFETY: `base` is one of the two valid 2 KB N32L403 flash pages (0x0801E800/0x0801F000).
        unsafe {
            ptr::copy_nonoverlapping(base as *const u8, out.as_mut_ptr(), PAGE_SIZE);
        }
        Ok(())
    }

    #[expect(unsafe_code, reason = "reads memory-mapped settings flash slice")]
    fn read_slice(&self, page: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        let base = Self::page_addr(page)?;
        if !is_valid_settings_page(base) || offset.saturating_add(out.len()) > PAGE_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        let src = base + offset as u32;
        // SAFETY: `src..src + out.len()` lies strictly inside the verified 2 KB settings page.
        unsafe {
            ptr::copy_nonoverlapping(src as *const u8, out.as_mut_ptr(), out.len());
        }
        Ok(())
    }

    #[expect(
        unsafe_code,
        reason = "unlocks N32L403 flash controller to erase one settings page"
    )]
    fn erase_page(&mut self, page: usize) -> Result<(), StorageError> {
        let _heater_guard = FlashHeaterGuard::try_acquire().ok_or(StorageError::HeaterActive)?;
        let base = Self::page_addr(page)?;
        if !is_valid_settings_page(base) {
            return Err(StorageError::OutOfBounds);
        }

        feed_iwdg();
        let _flash_lock = FlashUnlockGuard::unlock();
        // SAFETY: Exclusive settings page address verified above; heater is locked out and
        // _flash_lock re-locks FLASH_CTRL on every return path.
        unsafe {
            let flash = &*Flash::PTR;
            // FLASH.STS flags are write-1-to-clear.
            flash.flash_sts().write(|w| w.bits(FLASH_STS_CLRFLAG));
            Self::wait_ready(ERASE_TIMEOUT).map_err(|_| StorageError::EraseFailed)?;

            flash.flash_ctrl().modify(|_, w| w.per().set_bit());
            flash.flash_add().write(|w| w.bits(base));
            flash.flash_ctrl().modify(|_, w| w.start().set_bit());
            let res = Self::wait_ready(ERASE_TIMEOUT);
            flash.flash_ctrl().modify(|_, w| w.per().clear_bit());
            asm::dsb();
            asm::isb();
            feed_iwdg();
            res.map_err(|_| StorageError::EraseFailed)?;
        }
        Ok(())
    }

    #[expect(
        unsafe_code,
        reason = "programs 32-bit aligned words into settings flash page"
    )]
    fn write_slice(&mut self, page: usize, offset: usize, data: &[u8]) -> Result<(), StorageError> {
        let _heater_guard = FlashHeaterGuard::try_acquire().ok_or(StorageError::HeaterActive)?;
        let base = Self::page_addr(page)?;
        if !is_valid_settings_page(base)
            || !offset.is_multiple_of(4)
            || !data.len().is_multiple_of(4)
            || offset.saturating_add(data.len()) > PAGE_SIZE
        {
            return Err(StorageError::OutOfBounds);
        }

        feed_iwdg();
        let _flash_lock = FlashUnlockGuard::unlock();
        // SAFETY: Target range lies strictly within verified 2 KB settings page and is word-aligned;
        // _flash_lock re-locks FLASH_CTRL on every return path.
        unsafe {
            let flash = &*Flash::PTR;
            let mut idx = 0usize;
            while idx < data.len() {
                let addr = base + (offset + idx) as u32;
                if !is_valid_settings_word_addr(addr) {
                    return Err(StorageError::OutOfBounds);
                }
                let word =
                    u32::from_le_bytes([data[idx], data[idx + 1], data[idx + 2], data[idx + 3]]);
                flash.flash_sts().write(|w| w.bits(FLASH_STS_CLRFLAG));
                Self::wait_ready(PROGRAM_TIMEOUT)?;
                flash.flash_ctrl().modify(|_, w| w.pg().set_bit());
                ptr::write_volatile(addr as *mut u32, word);
                let res = Self::wait_ready(PROGRAM_TIMEOUT);
                flash.flash_ctrl().modify(|_, w| w.pg().clear_bit());
                asm::dsb();
                asm::isb();
                feed_iwdg();
                res?;
                if ptr::read_volatile(addr as *const u32) != word {
                    return Err(StorageError::VerifyFailed);
                }
                idx += 4;
            }
            Ok(())
        }
    }

    #[expect(
        unsafe_code,
        reason = "reads immutable stock factory calibration words at 0x0801F800"
    )]
    fn read_factory_cal(&self) -> Option<FactoryCalRaw> {
        // SAFETY: 0x0801_F800 is the valid, read-only top 2 KB flash page on N32L403.
        unsafe {
            let base = FACTORY_CAL_PAGE_ADDR as *const u32;
            Some(FactoryCalRaw {
                word0: ptr::read_volatile(base),
                word_140: ptr::read_volatile(base.add(0x16)),
                word_240: ptr::read_volatile(base.add(0x17)),
                word_340: ptr::read_volatile(base.add(0x18)),
            })
        }
    }
}
