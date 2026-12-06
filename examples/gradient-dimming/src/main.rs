//! Blocking (non-embassy) HUB75 demo driving a 64×64 panel with a 16-bit
//! bitplane framebuffer (no latch circuit), like the sibling `gradient`
//! example, but with two twists: it uses a deliberately **shallow** bit depth
//! and fades the whole panel **in and out** at run time.
//!
//! Select the target board with exactly one of the `esp32`, `esp32s3`,
//! `esp32c6`, or `esp32-trinity` features (`esp32-trinity` implies `esp32`,
//! sharing all ESP32-common setup). The framebuffer is the 16-bit
//! `plain` layout by default; enable the `row` feature to use the row-major
//! `plain::row` layout instead.
//!
//! The ISR runs the BCM refresh loop; the blocking `swap()` + `wait()` method
//! exchanges framebuffers without an async runtime. Everything runs in a
//! single `#[main]` loop.
//!
//! # Shallow bit depth
//!
//! `PLANES` sets the BCM colour depth: `PLANES` planes give `2^PLANES` levels
//! per channel. The default `gradient` example uses 6 planes (64 levels); this
//! one uses 3 (8 levels), so the gradient renders as a handful of hard steps.
//! That is the point: it makes the difference the dimming API makes obvious.
//!
//! # Fading with the OE window
//!
//! The brightness is faded by narrowing the per-row output-enable (`OE`) window
//! through the framebuffer's `BrightnessControl` API (`set_brightness()`,
//! `0`..=`255`) rather than by scaling the stored colour values. At 3 bits,
//! scaling the colours to dim would quickly collapse the eight levels into one
//! or two; the `OE` window instead dims every BCM plane by the same fraction,
//! so all eight levels and the colour balance survive the whole fade.
//!
//! Because the setters take `&mut self`, the level is applied to the hidden
//! buffer before each swap and to the idle buffer afterwards, as the
//! `BrightnessControl` docs require.
//!
//! This example draws a simple gradient on the display and shows the refresh
//! rate, the frame render time in milliseconds, a simple counter and the
//! current dim level.
//!
//! Note that you most likely need level converters 3.3v to 5v for all HUB75
//! signals.

#![no_std]
#![no_main]
#![allow(clippy::uninlined_format_args)]

use core::fmt;

#[cfg(feature = "defmt")]
use defmt::info;
#[cfg(feature = "defmt")]
use defmt_rtt as _;
use embedded_graphics::Drawable;
use embedded_graphics::geometry::Point;
use embedded_graphics::mono_font::MonoTextStyleBuilder;
use embedded_graphics::mono_font::ascii::FONT_5X7;
use embedded_graphics::pixelcolor::RgbColor;
use embedded_graphics::text::Alignment;
use embedded_graphics::text::Text;
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::gpio::Pin;
use esp_hal::main;
use esp_hal::time::Duration;
use esp_hal::time::Instant;
use esp_hal::time::Rate;
use esp_hub75::Color;
use esp_hub75::Hub75;
use esp_hub75::Hub75Config;
use esp_hub75::Hub75Pins16;
#[cfg(not(feature = "row"))]
use esp_hub75::framebuffer::bitplane::plain::DmaFrameBuffer;
#[cfg(feature = "row")]
use esp_hub75::framebuffer::bitplane::plain::row::DmaFrameBuffer;
use esp_hub75::framebuffer::compute_rows;
use heapless::String;
#[cfg(feature = "log")]
use log::info;

esp_bootloader_esp_idf::esp_app_desc!();

// ---- board selection check ----
// `esp32-trinity` implies `esp32`, so the chip features alone determine
// exclusivity.
#[cfg(any(
    all(feature = "esp32", feature = "esp32s3"),
    all(feature = "esp32", feature = "esp32c6"),
    all(feature = "esp32s3", feature = "esp32c6")
))]
compile_error!(
    "multiple board features enabled; enable exactly one of: `esp32`, `esp32s3`, `esp32c6`, \
     `esp32-trinity`"
);

macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write($val);
        x
    }};
}

const ROWS: usize = 64;
const COLS: usize = 64;
const NROWS: usize = compute_rows(ROWS);

// Deliberately shallow bit depth: 3 BCM planes give 8 levels per channel
// (every extra plane doubles the levels; the default `gradient` example uses
// 6, i.e. 64). Dimming by scaling the stored colours would collapse those
// eight levels almost immediately, while the runtime `OE`-window dimming used
// below keeps them all distinct and colour-balanced throughout the fade.
//
// One shallow value also works on every board: it stays far under the ESP32-C6
// `PARL_IO` per-transfer limit that forces the default example down to 5
// planes on that chip.
const PLANES: usize = 3;

const LINE0: i32 = ROWS as i32 - 1 - 21;
const LINE1: i32 = ROWS as i32 - 1 - 14;
const LINE2: i32 = ROWS as i32 - 1 - 7;
const LINE3: i32 = ROWS as i32 - 1;
const NBARS: i32 = ROWS as i32 / 8;

type FBType = DmaFrameBuffer<NROWS, COLS, PLANES>;

// Pixel-clock frequency, selected by the `20mhz` feature
cfg_select! {
    all(feature = "20mhz", feature = "esp32") => {
        // the ESP32's I2S peripheral seems to top out at 19 MHz.
        const RATE: Rate = Rate::from_mhz(19);
    }
    feature = "20mhz" => {
        const RATE: Rate = Rate::from_mhz(20);
    }
    _ => {
        const RATE: Rate = Rate::from_mhz(10);
    }
}

// Theoretical refresh rate for this configuration, computed at compile time
// from the framebuffer's BCM sequence and the pixel clock above.
const REFRESH_RATE: u32 = esp_hub75::refresh_hz::<FBType>(RATE);

unsafe extern "C" {
    static _stack_end_cpu0: u32;
    static _stack_start_cpu0: u32;
}

#[main]
fn main() -> ! {
    #[cfg(feature = "log")]
    esp_println::logger::init_logger(log::LevelFilter::Info);
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    info!("Main starting!");
    info!("main: stack size:  {}", unsafe {
        core::ptr::addr_of!(_stack_start_cpu0).offset_from(core::ptr::addr_of!(_stack_end_cpu0))
    });
    info!("ROWS: {}", ROWS);
    info!("COLS: {}", COLS);
    info!("PLANES: {}", PLANES);
    info!("Refresh rate: {} Hz", REFRESH_RATE);
    info!("FB size: {}", core::mem::size_of::<FBType>());

    info!("init framebuffers");
    let fb0 = mk_static!(FBType, FBType::new());
    let fb1 = mk_static!(FBType, FBType::new());

    // Start dark so the panel fades in from black instead of flashing at full
    // brightness on the first frame. fb0 is not being streamed yet (Hub75::new
    // is called below) and fb1 is the idle drawing buffer, so both setters are
    // safe here.
    fb0.set_brightness(0);
    fb1.set_brightness(0);

    info!("fb0: {:?}", fb0);
    info!("fb1: {:?}", fb1);

    let tx_descriptors = esp_hub75::hub75_dma_descriptors!(FBType);
    info!(
        "DMA descriptors: {} ({} bytes)",
        tx_descriptors.len(),
        core::mem::size_of_val(tx_descriptors)
    );

    // Board selection. `esp32-trinity` implies `esp32`, so its arm must
    // precede the plain `esp32` arm: cfg_select stops at the first match.
    cfg_select! {
        feature = "esp32c6" => {
            let pins = Hub75Pins16 {
                red1: peripherals.GPIO19.degrade(),
                grn1: peripherals.GPIO20.degrade(),
                blu1: peripherals.GPIO21.degrade(),
                red2: peripherals.GPIO22.degrade(),
                grn2: peripherals.GPIO23.degrade(),
                blu2: peripherals.GPIO15.degrade(),
                addr0: peripherals.GPIO10.degrade(),
                addr1: peripherals.GPIO8.degrade(),
                addr2: peripherals.GPIO1.degrade(),
                addr3: peripherals.GPIO0.degrade(),
                addr4: peripherals.GPIO11.degrade(),
                blank: peripherals.GPIO5.degrade(),
                clock: peripherals.GPIO7.degrade(),
                latch: peripherals.GPIO6.degrade(),
            };
            let hub75_peripheral = peripherals.PARL_IO;
            let hub75_dma = peripherals.DMA_CH0;
        }

        feature = "esp32s3" => {
            let pins = Hub75Pins16 {
                red1: peripherals.GPIO38.degrade(),
                grn1: peripherals.GPIO42.degrade(),
                blu1: peripherals.GPIO48.degrade(),
                red2: peripherals.GPIO47.degrade(),
                grn2: peripherals.GPIO2.degrade(),
                blu2: peripherals.GPIO21.degrade(),
                addr0: peripherals.GPIO14.degrade(),
                addr1: peripherals.GPIO46.degrade(),
                addr2: peripherals.GPIO13.degrade(),
                addr3: peripherals.GPIO9.degrade(),
                addr4: peripherals.GPIO3.degrade(),
                blank: peripherals.GPIO11.degrade(),
                clock: peripherals.GPIO12.degrade(),
                latch: peripherals.GPIO10.degrade(),
            };
            let hub75_peripheral = peripherals.LCD_CAM;
            let hub75_dma = peripherals.DMA_CH0;
        }

        feature = "esp32-trinity" => {
            let pins = Hub75Pins16 {
                red1: peripherals.GPIO25.degrade(),
                grn1: peripherals.GPIO26.degrade(),
                blu1: peripherals.GPIO27.degrade(),
                red2: peripherals.GPIO14.degrade(),
                grn2: peripherals.GPIO12.degrade(),
                blu2: peripherals.GPIO13.degrade(),
                addr0: peripherals.GPIO23.degrade(),
                addr1: peripherals.GPIO19.degrade(),
                addr2: peripherals.GPIO5.degrade(),
                addr3: peripherals.GPIO17.degrade(),
                addr4: peripherals.GPIO18.degrade(),
                blank: peripherals.GPIO15.degrade(),
                clock: peripherals.GPIO16.degrade(),
                latch: peripherals.GPIO4.degrade(),
            };
            let hub75_peripheral = peripherals.I2S0;
            let hub75_dma = peripherals.DMA_I2S0;
        }

        feature = "esp32" => {
            let pins = Hub75Pins16 {
                red1: peripherals.GPIO16.degrade(),
                grn1: peripherals.GPIO4.degrade(),
                blu1: peripherals.GPIO17.degrade(),
                red2: peripherals.GPIO18.degrade(),
                grn2: peripherals.GPIO5.degrade(),
                blu2: peripherals.GPIO19.degrade(),
                addr0: peripherals.GPIO15.degrade(),
                addr1: peripherals.GPIO13.degrade(),
                addr2: peripherals.GPIO12.degrade(),
                addr3: peripherals.GPIO14.degrade(),
                addr4: peripherals.GPIO2.degrade(),
                blank: peripherals.GPIO25.degrade(),
                clock: peripherals.GPIO27.degrade(),
                latch: peripherals.GPIO26.degrade(),
            };
            let hub75_peripheral = peripherals.I2S0;
            let hub75_dma = peripherals.DMA_I2S0;
        }

        _ => {
            compile_error!(
                "no board selected; enable exactly one of: `esp32`, `esp32s3`, `esp32c6`, \
                 `esp32-trinity`"
            );
        }
    }

    let hub75 = Hub75::new(
        hub75_peripheral,
        pins,
        hub75_dma,
        tx_descriptors,
        Hub75Config::new().with_frequency(RATE),
        &*fb0,
    )
    .expect("failed to create Hub75");

    // fb0 is now displayed by the ISR; fb1 is our idle drawing buffer.
    let mut fb = fb1;

    let fps_style = MonoTextStyleBuilder::new()
        .font(&FONT_5X7)
        .text_color(Color::YELLOW)
        .background_color(Color::BLACK)
        .build();

    // Milliseconds the previous frame took to draw into the framebuffer.
    let mut render_ms = 0u64;

    let mut simple_counter = 0u32;
    let mut counter_start = Instant::now();

    // Fade timing. The dim level is derived from elapsed wall-clock time rather
    // than a per-frame counter, so the fade takes the same time regardless of
    // the render/refresh rate.
    const FADE_PERIOD_MS: u64 = 4000; // 2 s fading in, 2 s fading out
    const FADE_HALF_MS: u64 = FADE_PERIOD_MS / 2;
    let fade_start = Instant::now();

    loop {
        let render_start = Instant::now();

        // Triangle wave 0 -> 255 -> 0 over FADE_PERIOD_MS. `set_brightness`
        // dims by narrowing the per-row OE window (see `BrightnessControl`):
        // every BCM plane is scaled by the same fraction, so the shallow 3-bit
        // gradient keeps all eight levels even at the dimmest point.
        let phase = fade_start.elapsed().as_millis() % FADE_PERIOD_MS;
        let triangle = if phase < FADE_HALF_MS {
            phase
        } else {
            FADE_PERIOD_MS - phase
        };
        let level = (triangle * 255 / FADE_HALF_MS) as u8;

        fb.erase();

        const STEP: u8 = (256 / COLS) as u8;
        for x in 0..COLS {
            let brightness = (x as u8) * STEP;
            for y in 0..NBARS {
                fb.set_pixel(Point::new(x as i32, y), Color::new(brightness, 0, 0));
                fb.set_pixel(
                    Point::new(x as i32, y + NBARS),
                    Color::new(0, brightness, 0),
                );
                fb.set_pixel(
                    Point::new(x as i32, y + 2 * NBARS),
                    Color::new(0, 0, brightness),
                );
            }
        }

        let mut buffer: String<64> = String::new();

        fmt::write(&mut buffer, format_args!("Refresh: {:4}", REFRESH_RATE)).unwrap();
        Text::with_alignment(
            buffer.as_str(),
            Point::new(0, LINE3),
            fps_style,
            Alignment::Left,
        )
        .draw(fb)
        .unwrap();

        buffer.clear();
        fmt::write(&mut buffer, format_args!("Render: {:>3}ms", render_ms)).unwrap();
        Text::with_alignment(
            buffer.as_str(),
            Point::new(0, LINE2),
            fps_style,
            Alignment::Left,
        )
        .draw(fb)
        .unwrap();

        buffer.clear();
        fmt::write(&mut buffer, format_args!("Simple: {:5}", simple_counter)).unwrap();
        Text::with_alignment(
            buffer.as_str(),
            Point::new(0, LINE1),
            fps_style,
            Alignment::Left,
        )
        .draw(fb)
        .unwrap();

        buffer.clear();
        let dim_pct = u32::from(level) * 100 / 255;
        fmt::write(&mut buffer, format_args!("Dim:   {:3}%", dim_pct)).unwrap();
        Text::with_alignment(
            buffer.as_str(),
            Point::new(0, LINE0),
            fps_style,
            Alignment::Left,
        )
        .draw(fb)
        .unwrap();

        // Time taken to draw this frame into the framebuffer (erase, gradient
        // and status text). The value shown above is therefore from the
        // previous frame, which is indistinguishable at panel refresh rates.
        render_ms = render_start.elapsed().as_millis();

        // Apply the fade to the buffer we are about to present. It is the idle
        // buffer here, so it is safe to touch while the other one is streamed.
        fb.set_brightness(level);

        fb = hub75
            .swap(fb)
            .expect("swap already in flight")
            .wait()
            .expect("DMA transfer failed");

        // `wait()` handed back the other buffer, now idle. Keep it in sync so
        // the next frame starts from the same level; the setter is absolute and
        // idempotent, so applying it again is cheap.
        fb.set_brightness(level);

        // Increment the simple counter once every ~100 ms.
        if counter_start.elapsed() >= Duration::from_millis(100) {
            if simple_counter >= 99999 {
                simple_counter = 0;
            } else {
                simple_counter += 1;
            }
            counter_start = Instant::now();
        }
    }
}
