use core::cell::{Cell, RefCell};

use async_scheduler::sync::mailbox::Mailbox;
use critical_section::Mutex;
use rtt_target::debug_rprintln;
use scopeguard::defer;
use static_cell::StaticCell;
use stm32g0_hal::pac::{CRS, Interrupt, NVIC, USB, interrupt};
use stm32g0_hal::rcc::{Rcc, ResetEnable};
use usb_device::LangID;
use usb_device::bus::{UsbBus as _, UsbBusAllocator};
use usb_device::device::{
    StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbVidPid,
};

use firmware::error::Error;

use crate::board::I2cError;

pub type UsbBus = stm32g0_hal::usb::Bus<stm32g0_hal::pac::USB>;
pub type CdcAcm = usbd_serial::CdcAcmClass<'static, UsbBus>;
pub type Usb = UsbDevice<'static, UsbBus>;

const CDC_MAX_PACKET_SIZE: usize = 64;

pub struct UsbPowerControl;

impl firmware::types::OnOff for UsbPowerControl {
    fn on(&mut self) {
        critical_section::with(|cs| {
            let prev_state = USB_POWER.borrow(cs).replace(PowerState::ExternalPower);

            if prev_state != PowerState::ExternalPower {
                start_usb(cs);
            }
        });
    }

    fn off(&mut self) {
        critical_section::with(|cs| {
            let prev_state = USB_POWER.borrow(cs).replace(PowerState::Battery);

            if prev_state != PowerState::Battery {
                // If bus is already in suspend, turn off USB
                let borrow = USB_DEVICE.borrow_ref(cs);
                if borrow.as_ref().unwrap().state() == UsbDeviceState::Suspend {
                    drop(borrow);
                    stop_usb(cs);
                }
            }
        });
    }
}

struct BufferedCdcAcm {
    cdcacm: CdcAcm,
    read_buffer: [u8; CDC_MAX_PACKET_SIZE],
    read_offset: usize,
    read_bytes_in_buffer: usize,
    write_buffer: [u8; CDC_MAX_PACKET_SIZE],
    write_bytes_in_buffer: usize,
    need_zlp: bool,
}

impl BufferedCdcAcm {
    fn new(cdcacm: CdcAcm) -> Self {
        Self {
            cdcacm,
            read_buffer: [0; CDC_MAX_PACKET_SIZE],
            read_offset: 0,
            read_bytes_in_buffer: 0,
            write_buffer: [0; CDC_MAX_PACKET_SIZE],
            write_bytes_in_buffer: 0,
            need_zlp: false,
        }
    }

    fn clear_tx(&mut self) {
        self.write_bytes_in_buffer = 0;
        self.need_zlp = false;
    }

    fn clear(&mut self) {
        self.read_offset = 0;
        self.read_bytes_in_buffer = 0;
        self.clear_tx();
    }

    /// Reads data to internal buffer and pauses the endpoint until buffer is consumed.
    fn poll_read(&mut self, bus: &UsbBus) -> Result<(), usbd_serial::UsbError> {
        // Pause endpoint so host won't send the next packet until we have buffer space.
        self.pause(bus);

        let result = self
            .cdcacm
            .read_packet(&mut self.read_buffer)
            .and_then(|bytes_read| {
                if self.read_bytes_in_buffer == 0 || bytes_read == 0 {
                    // No buffer overrun.
                    if bytes_read > 0 {
                        self.read_offset = 0;
                        self.read_bytes_in_buffer = bytes_read;
                    }

                    if self.read_bytes_in_buffer == 0 {
                        Err(usbd_serial::UsbError::WouldBlock)
                    } else {
                        Ok(())
                    }
                } else {
                    // Shouldn't happen, but handle it anyway.
                    self.read_offset = 0;
                    self.read_bytes_in_buffer = bytes_read;

                    Err(usbd_serial::UsbError::BufferOverflow)
                }
            });

        self.unpause_if_empty(bus);

        result
    }

    /// Flushes buffered TX bytes (or a trailing ZLP after a 64-byte packet) to the IN endpoint.
    fn poll_write(&mut self) -> Result<(), usbd_serial::UsbError> {
        if self.write_bytes_in_buffer == 0 {
            if !self.need_zlp {
                // Do not return Ok: Ok signals that buffered TX space was just freed.
                return Err(usbd_serial::UsbError::WouldBlock);
            }

            return match self.cdcacm.write_packet(&[]) {
                Ok(_) => {
                    self.need_zlp = false;
                    Ok(())
                }
                Err(usbd_serial::UsbError::WouldBlock) => Err(usbd_serial::UsbError::WouldBlock),
                Err(err) => {
                    self.need_zlp = false;
                    Err(err)
                }
            };
        }

        let bytes_to_write = self.write_bytes_in_buffer;
        match self
            .cdcacm
            .write_packet(&self.write_buffer[..bytes_to_write])
        {
            Ok(bytes_written) => {
                if bytes_written < bytes_to_write {
                    self.write_buffer
                        .copy_within(bytes_written..bytes_to_write, 0);
                    self.write_bytes_in_buffer = bytes_to_write - bytes_written;
                    self.need_zlp = false;
                } else {
                    self.write_bytes_in_buffer = 0;
                    // USB bulk transfers only complete on the host when terminated by a packet
                    // shorter than max_packet_size, so schedule a ZLP after full-size packets.
                    self.need_zlp = bytes_written == CDC_MAX_PACKET_SIZE;
                }
                Ok(())
            }
            Err(usbd_serial::UsbError::WouldBlock) => Err(usbd_serial::UsbError::WouldBlock),
            Err(err) => {
                // Drop buffered bytes if the endpoint is disabled or stalled so stale data
                // cannot wedge future writes.
                self.clear_tx();
                Err(err)
            }
        }
    }

    /// Reads data from internal buffer.
    fn read(&mut self, bus: &UsbBus, buf: &mut [u8]) -> usize {
        let bytes_to_copy = buf.len().min(self.read_bytes_in_buffer);

        if bytes_to_copy != 0 {
            buf[..bytes_to_copy].copy_from_slice(
                &self.read_buffer[self.read_offset..self.read_offset + bytes_to_copy],
            );
            self.read_offset += bytes_to_copy;
            self.read_bytes_in_buffer -= bytes_to_copy;
        }

        self.unpause_if_empty(bus);

        debug_rprintln!("ser read {} {}", self.read_bytes_in_buffer, bytes_to_copy);

        bytes_to_copy
    }

    /// Buffers and transmits as many bytes from `buf` as possible without blocking.
    fn write(&mut self, buf: &[u8]) -> usize {
        // Flush any pending packet first in case the IN endpoint became ready without an ISR.
        let _ = self.poll_write();

        let mut remaining = buf;
        while !remaining.is_empty() {
            let free = self.write_buffer.len() - self.write_bytes_in_buffer;
            if free == 0 {
                break;
            }

            let bytes_to_copy = remaining.len().min(free);
            self.write_buffer
                [self.write_bytes_in_buffer..self.write_bytes_in_buffer + bytes_to_copy]
                .copy_from_slice(&remaining[..bytes_to_copy]);
            self.write_bytes_in_buffer += bytes_to_copy;
            remaining = &remaining[bytes_to_copy..];

            if self.poll_write().is_err() {
                break;
            }
        }

        buf.len() - remaining.len()
    }

    /// Sets NACK on the rx endpoint
    fn pause(&self, bus: &UsbBus) {
        bus.set_paused(self.cdcacm.read_ep(), true);
    }

    /// Removes NACK from the rx endpoint if buffer is empty.
    fn unpause_if_empty(&self, bus: &UsbBus) {
        if self.read_bytes_in_buffer == 0 {
            // Buffer is empty, allow new data to come in.
            bus.set_paused(self.cdcacm.read_ep(), false);
        }
    }
}

type MutexWithSerialPort = Mutex<RefCell<Option<BufferedCdcAcm>>>;
type MutexWithUsbDevice = Mutex<RefCell<Option<Usb>>>;
type MutexWithPowerState = Mutex<Cell<PowerState>>;

pub struct UsbSerialPort {
    port: &'static MutexWithSerialPort,
    bus: &'static MutexWithUsbDevice,
    read_in_progress: Cell<bool>,
    read_event: &'static Mailbox<()>,
    write_in_progress: Cell<bool>,
    write_event: &'static Mailbox<()>,
}

impl UsbSerialPort {
    fn new(
        port: &'static MutexWithSerialPort,
        bus: &'static MutexWithUsbDevice,
        read_event: &'static Mailbox<()>,
        write_event: &'static Mailbox<()>,
    ) -> Self {
        Self {
            port,
            bus,
            read_in_progress: Cell::new(false),
            read_event,
            write_in_progress: Cell::new(false),
            write_event,
        }
    }

    #[allow(unused)]
    pub async fn async_read(&self, buf: &mut [u8]) -> Result<usize, Error<I2cError>> {
        if self.read_in_progress.replace(true) {
            return Err(Error::Busy);
        }
        defer! {
            self.read_in_progress.set(false);
        }

        let bytes_read = loop {
            let read_result = critical_section::with(|cs| {
                if !USB_RUNNING.borrow(cs).get() {
                    return None;
                }
                let mut usb_device_ref = self.bus.borrow_ref_mut(cs);
                let mut serial_ref = self.port.borrow_ref_mut(cs);

                usb_device_ref
                    .as_mut()
                    .zip(serial_ref.as_mut())
                    .map(|(device, serial)| serial.read(device.bus(), buf))
            });

            if let Some(bytes_read) = read_result
                && bytes_read > 0
            {
                break bytes_read;
            }

            self.read_event.read().await?;
        };

        Ok(bytes_read)
    }

    fn write_chunk(&self, buf: &[u8]) -> Result<usize, Error<I2cError>> {
        critical_section::with(|cs| {
            if !USB_RUNNING.borrow(cs).get() {
                return Some(0);
            }
            let usb_device_ref = self.bus.borrow_ref(cs);
            let mut serial_ref = self.port.borrow_ref_mut(cs);
            let (usb_device, serial) = usb_device_ref.as_ref().zip(serial_ref.as_mut())?;

            if usb_device.state() != UsbDeviceState::Configured {
                serial.clear_tx();
                return Some(0);
            }

            Some(serial.write(buf))
        })
        .ok_or(Error::Uninitialized)
    }

    #[allow(unused)]
    pub async fn async_write(&self, buf: &[u8]) -> Result<usize, Error<I2cError>> {
        if self.write_in_progress.replace(true) {
            return Err(Error::Busy);
        }
        defer! {
            self.write_in_progress.set(false);
        }

        let mut bytes = buf;
        while !bytes.is_empty() {
            let bytes_written = self.write_chunk(bytes)?;
            bytes = &bytes[bytes_written..];

            if !bytes.is_empty() {
                self.write_event.read().await?;
            }
        }

        Ok(buf.len())
    }
}

impl firmware::types::UsbSerial for UsbSerialPort {
    type Error = Error<I2cError>;

    fn write(&self, buf: &[u8]) -> Result<usize, Self::Error> {
        if self.write_in_progress.replace(true) {
            return Err(Error::Busy);
        }
        defer! {
            self.write_in_progress.set(false);
        }

        self.write_chunk(buf)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum PowerState {
    ExternalPower,
    Battery,
}

static USB_ALLOCATOR: StaticCell<UsbBusAllocator<UsbBus>> = StaticCell::new();
static USB_RCC: Mutex<RefCell<Option<Rcc>>> = Mutex::new(RefCell::new(None));
static USB_SERIAL: MutexWithSerialPort = Mutex::new(RefCell::new(None));
static USB_DEVICE: MutexWithUsbDevice = Mutex::new(RefCell::new(None));
static USB_READ_EVENT: Mailbox<()> = Mailbox::new();
static USB_WRITE_EVENT: Mailbox<()> = Mailbox::new();
static USB_POWER: MutexWithPowerState = Mutex::new(Cell::new(PowerState::Battery));
static USB_RUNNING: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

#[interrupt]
fn UCPD1_UCPD2_USB() {
    debug_rprintln!("USB interrupt");
    critical_section::with(|cs| {
        if !USB_RUNNING.borrow(cs).get() {
            return;
        }

        let mut usb_device_ref = USB_DEVICE.borrow_ref_mut(cs);
        let mut serial_ref = USB_SERIAL.borrow_ref_mut(cs);

        let (usb_device, serial) = usb_device_ref
            .as_mut()
            .zip(serial_ref.as_mut())
            .expect("USB interrupt with uninitialized USB device");

        let prev_state = usb_device.state();
        if usb_device.poll(&mut [&mut serial.cdcacm]) {
            match serial.poll_read(usb_device.bus()) {
                Ok(_) => {
                    // Read some data, wakeup coroutine.
                    USB_READ_EVENT.post(());
                }
                Err(usbd_serial::UsbError::WouldBlock) => { /* false trigger, ignore */ }
                Err(err) => {
                    // TODO: pass error to reader?
                    debug_rprintln!("USB serial read error: {:?}", err);
                }
            }
            match serial.poll_write() {
                Ok(_) => {
                    // Wrote some data, buffer is free, wakeup coroutine.
                    USB_WRITE_EVENT.post(());
                }
                Err(usbd_serial::UsbError::WouldBlock) => { /* false trigger, ignore */ }
                Err(err) => {
                    // TODO: pass error to writer?
                    debug_rprintln!("USB serial write error: {:?}", err);
                }
            }
        }

        let new_state = usb_device.state();
        if prev_state != UsbDeviceState::Configured && new_state == UsbDeviceState::Configured {
            USB_WRITE_EVENT.post(());
        } else if matches!(
            new_state,
            UsbDeviceState::Default | UsbDeviceState::Addressed
        ) {
            serial.clear_tx();
        }

        if new_state == UsbDeviceState::Suspend {
            // If USB is suspended and we are on battery power, shutdown USB
            if USB_POWER.borrow(cs).get() == PowerState::Battery {
                drop(usb_device_ref);
                drop(serial_ref);

                stop_usb(cs);
            } else if prev_state == UsbDeviceState::Suspend {
                // usb-device ignores PollResult::Suspend when already in UsbDeviceState::Suspend
                // without calling bus.suspend(). Re-assert SUSPEN if power_up() cleared it so
                // SUSPM does not re-fire every 3 ms on a charger without USB SOF traffic.
                usb_device.bus().suspend();
            }
        }
    });
}

fn start_usb(cs: critical_section::CriticalSection<'_>) {
    if USB_RUNNING.borrow(cs).replace(true) {
        return;
    }
    debug_rprintln!("starting USB");

    {
        let mut rcc_ref = USB_RCC.borrow_ref_mut(cs);
        let rcc = rcc_ref.as_mut().expect("USB RCC not initialized");
        rcc.enable_hsi48();
        CRS::enable(rcc);
        USB::enable(rcc);
    }
    // Allow APB clock gating to take effect before accessing USB registers.
    cortex_m::asm::dsb();

    let borrow = USB_DEVICE.borrow_ref(cs);
    let bus = borrow.as_ref().unwrap().bus();
    bus.power_up();
    bus.enable_interrupts();
    USB_WRITE_EVENT.post(());
}

fn stop_usb(cs: critical_section::CriticalSection<'_>) {
    if !USB_RUNNING.borrow(cs).replace(false) {
        return;
    }
    debug_rprintln!("shutting down USB");

    {
        let borrow = USB_DEVICE.borrow_ref(cs);
        let bus = borrow.as_ref().unwrap().bus();
        bus.disable_interrupts();
        bus.power_down();
    }
    if let Some(serial) = USB_SERIAL.borrow_ref_mut(cs).as_mut() {
        serial.clear();
    }
    NVIC::unpend(Interrupt::UCPD1_UCPD2_USB);

    let mut rcc_ref = USB_RCC.borrow_ref_mut(cs);
    let rcc = rcc_ref.as_mut().expect("USB RCC not initialized");
    // RM0444 §5.2.3 keeps HSI48 forced on in hardware while USBSEL selects HSI48 and USB is
    // enabled, so gate USB and CRS peripheral clocks before disabling HSI48.
    USB::disable(rcc);
    CRS::disable(rcc);
    rcc.disable_hsi48();
}

pub(super) fn serial_port(usb: UsbBus, rcc: Rcc) -> UsbSerialPort {
    let usb_bus = USB_ALLOCATOR.init(UsbBusAllocator::new(usb));
    critical_section::with(|cs| {
        USB_RCC.replace(cs, Some(rcc));
        USB_SERIAL.replace(
            cs,
            Some(BufferedCdcAcm::new(usbd_serial::CdcAcmClass::new(
                usb_bus,
                CDC_MAX_PACKET_SIZE as u16,
            ))),
        );
        USB_DEVICE.replace(
            cs,
            Some(
                UsbDeviceBuilder::new(usb_bus, UsbVidPid(0x5824, 0x5432))
                    .strings(&[StringDescriptors::new(LangID::EN)
                        .product("Weather Station")
                        .manufacturer("Blaze")
                        .serial_number("unique")])
                    .expect("Failed to set strings")
                    .composite_with_iads()
                    .device_release(0x0001)
                    .self_powered(true)
                    .build(),
            ),
        );
        // UsbDeviceBuilder::build() powers up the transceiver and DP pull-up. Shut USB down so
        // hardware matches the initial PowerState::Battery state until Charger::task checks PG.
        USB_RUNNING.borrow(cs).set(true);
        stop_usb(cs);
    });

    UsbSerialPort::new(&USB_SERIAL, &USB_DEVICE, &USB_READ_EVENT, &USB_WRITE_EVENT)
}
