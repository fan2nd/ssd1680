#![no_std]
use core::convert::Infallible;

use embedded_graphics_core::Pixel;
use embedded_graphics_core::pixelcolor::BinaryColor;
use embedded_graphics_core::prelude::{DrawTarget, OriginDimensions, Point, Size};
use embedded_hal::digital::OutputPin;
use embedded_hal::spi::SpiDevice;

pub struct Ssd1680<SPI, DC> {
    spidevice: SPI,
    dc: DC,
    not_busy: bool,
    state: Ssd1680State,
}
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Ssd1680State {
    #[default]
    Uninit,
    HardReset,
    SoftReset,
    FastInit1,
    FastInit2,
    PartRefresh,
}

/// Error type for SSD1680 operations
#[derive(thiserror::Error, Debug)]
pub enum Error<E> {
    #[error("Spi Error.")]
    Spi(E),
    #[error("Busy Not Ready, please call `assert_not_busy()` after busy is not high level.")]
    BusyNotReady,
    #[error("Cureent ssd1680 state {0:?} not correct.")]
    IncorrectState(Ssd1680State),
}

impl<SPI, DC> Ssd1680<SPI, DC>
where
    SPI: SpiDevice,
    DC: OutputPin,
{
    pub fn new(spidevice: SPI, dc: DC) -> Self {
        Self {
            spidevice,
            dc,
            not_busy: false,
            state: Default::default(),
        }
    }
    /// # Safety
    ///
    /// Make sure you performed a hardware reset.
    pub unsafe fn assert_hard_reset(&mut self) {
        self.state = Ssd1680State::HardReset;
        self.not_busy = false;
    }
    /// # Safety
    ///
    /// Make sure busy pin has been low level.
    pub unsafe fn assert_not_busy(&mut self) {
        self.not_busy = true;
    }

    fn check_eq(&self, state: Ssd1680State) -> Result<(), Error<SPI::Error>> {
        if self.state != state {
            return Err(Error::IncorrectState(self.state));
        }
        if !self.not_busy {
            return Err(Error::BusyNotReady);
        }
        Ok(())
    }

    fn check_ge(&self, state: Ssd1680State) -> Result<(), Error<SPI::Error>> {
        if self.state < state {
            return Err(Error::IncorrectState(self.state));
        }
        if !self.not_busy {
            return Err(Error::BusyNotReady);
        }
        Ok(())
    }

    pub fn soft_reset(&mut self) -> Result<(), Error<SPI::Error>> {
        self.check_eq(Ssd1680State::HardReset)?;
        self.send_command(Command::SwReset)?;
        self.state = Ssd1680State::SoftReset;
        self.not_busy = false;
        Ok(())
    }

    pub fn init_fast_seq1(&mut self) -> Result<(), Error<SPI::Error>> {
        self.check_eq(Ssd1680State::SoftReset)?;
        self.send_command_data(Command::TemperatureSensorControl, &[0x80])?;
        self.send_command_data(Command::DisplayUpdateControl2, &[0xb1])?;
        self.send_command(Command::MasterActivation)?;
        self.state = Ssd1680State::FastInit1;
        self.not_busy = false;
        Ok(())
    }

    pub fn init_fast_seq2(&mut self) -> Result<(), Error<SPI::Error>> {
        self.check_eq(Ssd1680State::FastInit1)?;
        self.send_command_data(Command::TemperatureSensorControlWrite, &[0x64, 0x00])?;
        self.send_command_data(Command::DisplayUpdateControl2, &[0x91])?;
        self.send_command(Command::MasterActivation)?;
        self.state = Ssd1680State::FastInit2;
        self.not_busy = false;
        Ok(())
    }

    pub fn full_update(&mut self, buffer: &[u8]) -> Result<(), Error<SPI::Error>> {
        self.check_ge(Ssd1680State::SoftReset)?;
        self.write_bw(buffer)?;
        self.send_command_data(Command::DisplayUpdateControl2, &[0xf7])?;
        self.send_command(Command::MasterActivation)?;
        self.state = Ssd1680State::SoftReset;
        self.not_busy = false;
        Ok(())
    }

    pub fn fast_update(&mut self, buffer: &[u8]) -> Result<(), Error<SPI::Error>> {
        self.check_eq(Ssd1680State::FastInit2)?;
        self.write_bw(buffer)?;
        self.send_command_data(Command::DisplayUpdateControl2, &[0xc7])?;
        self.send_command(Command::MasterActivation)?;
        self.not_busy = false;
        Ok(())
    }

    pub fn part_update(&mut self, buffer: &[u8]) -> Result<(), Error<SPI::Error>> {
        self.check_ge(Ssd1680State::FastInit2)?;
        self.send_command_data(Command::BorderWaveformControl, &[0x80])?;
        // self.write_red(buffer)?;
        self.write_bw(buffer)?;
        self.send_command_data(Command::DisplayUpdateControl2, &[0xff])?;
        self.send_command(Command::MasterActivation)?;
        self.state = Ssd1680State::PartRefresh;
        self.not_busy = false;
        Ok(())
    }

    fn send_command(&mut self, command: Command) -> Result<(), Error<SPI::Error>> {
        self.dc.set_low().unwrap();
        self.spidevice.write(&[command as u8]).map_err(Error::Spi)
    }

    fn send_command_data(
        &mut self,
        command: Command,
        data: &[u8],
    ) -> Result<(), Error<SPI::Error>> {
        self.send_command(command)?;
        self.dc.set_high().unwrap();
        self.spidevice.write(data).map_err(Error::Spi)
    }

    fn write_bw(&mut self, data: &[u8]) -> Result<(), Error<SPI::Error>> {
        self.send_command_data(Command::WriteRamBlackWhite, data)
    }
}

/// SSD1680 commands
#[repr(u8)]
#[derive(Debug, Clone, Copy)]
#[allow(unused)]
enum Command {
    DriverOutputControl = 0x01,
    GateDrivingVoltageControl = 0x03,
    SourceDrivingVoltageControl = 0x04,
    BoosterSoftStartControl = 0x0C,
    DeepSleepMode = 0x10,
    DataEntryModeSetting = 0x11,
    SwReset = 0x12,
    HvReadyDetection = 0x14,
    VciDetection = 0x15,
    TemperatureSensorControl = 0x18,
    TemperatureSensorControlWrite = 0x1a,
    TemperatureSensorControlRead = 0x1b,
    MasterActivation = 0x20,
    DisplayUpdateControl1 = 0x21,
    DisplayUpdateControl2 = 0x22,
    WriteRamBlackWhite = 0x24,
    WriteRamRed = 0x26,
    ReadRam = 0x27,
    VcomSense = 0x28,
    VcomSenseDuration = 0x29,
    ProgramVcomOtp = 0x2A,
    WriteVcomRegister = 0x2C,
    StateBitRead = 0x2F,
    WriteLutRegister = 0x32,
    BorderWaveformControl = 0x3C,
    EndOption = 0x3F,
    SetRamXAddressStartEnd = 0x44,
    SetRamYAddressStartEnd = 0x45,
    AutoWriteRedRam = 0x46,
    AutoWriteBwRam = 0x47,
    SetRamXAddressCounter = 0x4E,
    SetRamYAddressCounter = 0x4F,
    Nop = 0x7F,
}

pub struct Ssd1680Buffer<const WIDTH: usize, const HEIGHT: usize, const BUFFER_LEN: usize>(
    pub [u8; BUFFER_LEN],
);
impl<const WIDTH: usize, const HEIGHT: usize, const BUFFER_LEN: usize> Default
    for Ssd1680Buffer<WIDTH, HEIGHT, BUFFER_LEN>
{
    fn default() -> Self {
        Self::new()
    }
}
impl<const WIDTH: usize, const HEIGHT: usize, const BUFFER_LEN: usize>
    Ssd1680Buffer<WIDTH, HEIGHT, BUFFER_LEN>
{
    pub const fn new() -> Self {
        Self([0; BUFFER_LEN])
    }
}

impl<const WIDTH: usize, const HEIGHT: usize, const BUFFER_LEN: usize> OriginDimensions
    for Ssd1680Buffer<WIDTH, HEIGHT, BUFFER_LEN>
{
    fn size(&self) -> Size {
        Size {
            width: WIDTH as u32,
            height: HEIGHT as u32,
        }
    }
}
impl<const WIDTH: usize, const HEIGHT: usize, const BUFFER_LEN: usize> DrawTarget
    for Ssd1680Buffer<WIDTH, HEIGHT, BUFFER_LEN>
{
    type Color = BinaryColor;
    type Error = Infallible;
    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = embedded_graphics_core::Pixel<Self::Color>>,
    {
        pixels.into_iter().for_each(|pixel| {
            let Pixel(Point { x, y }, color) = pixel;
            if x < 0 || x >= WIDTH as i32 || y < 0 || y >= HEIGHT as i32 {
                return;
            }
            let x = WIDTH - 1 - (x as usize);
            let y = y as usize;
            let byte_index = y * ((WIDTH + 7) >> 3) + (x >> 3);
            let byte_offset = 7 - (x & 0b111);
            match color {
                BinaryColor::On => self.0[byte_index] |= 1 << byte_offset,
                BinaryColor::Off => self.0[byte_index] &= !(1 << byte_offset),
            }
        });
        Ok(())
    }
}
