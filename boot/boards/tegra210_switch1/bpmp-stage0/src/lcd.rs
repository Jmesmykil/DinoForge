//! Self-contained `#![no_std]` ARMv4T Nintendo Switch 1 (`T210`/`T210B01`) LCD bringup
//! and landscape-rotated (`1280×720` -> `720×1280`) early boot console for BPMP Stage-0.
//!
//! Brings up `MAX77620` LDO0, `PMC` `DISA`/`SOR`, `CAR` `PLLD` + clocks, `TPS65132` ±5.4V,
//! `MIPI-DSI` (`JDI`/`Innolux`/`AUO` DCS), `MIPI_CAL`, `DC0` `720×1280` continuous pitch
//! scanout, and `LM36922`/`PWM0` backlight with strictly bounded polls for QEMU safety.

use core::ptr::{read_volatile, write_volatile};

const DC0: u32 = 0x5420_0000; const DSI: u32 = 0x5430_0000; const BPMP_CACHE: u32 = 0x5004_0000;
const TMRUS: u32 = 0x6000_5010; const CAR: u32 = 0x6000_6000; const GPIO: u32 = 0x6000_D000;
const APB_MISC: u32 = 0x7000_0000; const PINMUX: u32 = 0x7000_3000; const PWM: u32 = 0x7000_A000;
const I2C5: u32 = 0x7000_D000; const PMC: u32 = 0x7000_E400;
const MIPI_CAL: u32 = 0x700E_3000;

const PHYS_W: usize = 720; const PHYS_H: usize = 1280;
const LOG_W: usize = 1280; const LOG_H: usize = 720;
const HDR_H: usize = 44; const MARGIN_X: usize = 16; const TEXT_Y0: usize = HDR_H + 12;
const CELL_W: usize = 12; const CELL_H: usize = 16;
const MAX_COLS: usize = (LOG_W - MARGIN_X * 2) / CELL_W;
const MAX_ROWS: usize = (LOG_H - TEXT_Y0 - 8) / CELL_H;

const BG_NAVY: u32 = 0xFF0B_1020; const HDR_BG: u32 = 0xFF10_2340; const FATAL_BG: u32 = 0xFFD9_2626;
const FG_WHITE: u32 = 0xFFF1_F5F9; const FG_CYAN: u32 = 0xFF38_BDF8; const FG_YELLOW: u32 = 0xFFFA_CC15;

static mut ACTIVE_FB: u32 = 0;
static mut CUR_COL: usize = 0;
static mut CUR_ROW: usize = 0;

#[inline(always)]
fn rd(addr: u32) -> u32 { unsafe { read_volatile(addr as *const u32) } }
#[inline(always)]
fn wr(addr: u32, val: u32) { unsafe { write_volatile(addr as *mut u32, val) } }
fn wr_seq(base: u32, seq: &[(u16, u32)]) { for &(o, v) in seq { wr(base + o as u32, v); } }

/// Bounded microsecond wait calibrated for 408 MHz BPMP SCLK (never exits early on real silicon,
/// while still breaking promptly if `TMRUS` is stationary on a mock/QEMU stub).
fn usleep_fast(us: u32) {
    if us == 0 { return; }
    let start = rd(TMRUS);
    let (mut ticked, mut spins) = (false, 0u32);
    let limit = us.saturating_mul(2048).saturating_add(65_536);
    while rd(TMRUS).wrapping_sub(start) < us {
        if rd(TMRUS) != start { ticked = true; }
        spins = spins.wrapping_add(1);
        if (!ticked && spins >= 20_000) || spins >= limit { break; }
    }
}

fn i2c_load_cfg(base: u32) {
    wr(base + 0x8C, 0x25);
    for _ in 0..20 { if (rd(base + 0x8C) & 1) == 0 { break; } usleep_fast(1); }
}

fn i2c_write(base: u32, addr: u8, reg: u8, val: u8) {
    wr(base + 0x04, ((addr as u32) & 0x7F) << 1);
    wr(base + 0x0C, ((val as u32) << 8) | (reg as u32));
    let cnfg = (1 << 1) | (2 << 12) | (1 << 11);
    wr(base + 0x00, cnfg);
    i2c_load_cfg(base);
    wr(base + 0x00, cnfg | (1 << 9));
    for _ in 0..4096 { if (rd(base + 0x1C) & (1 << 8)) == 0 { break; } }
}

fn plld_enable(divp: u32, divn: u32, lowpower: bool, t210: bool) {
    let div = (divp << 20) | (divn << 11) | 1;
    let sdm = if lowpower && t210 { 0x0AAA } else { 0xFC00 };
    wr(CAR + 0x138, 2 << 29);
    wr(CAR + 0x0D0, (1 << 30) | (1 << 27) | div);
    wr(CAR + 0x0D8, if t210 { 0x20 } else { 0 });
    wr(CAR + 0x0DC, (1 << 21) | (1 << 19) | (1 << 18) | (1 << 16) | sdm);
    for _ in 0..1000 { if (rd(CAR + 0x0D0) & (1 << 27)) != 0 { break; } usleep_fast(1); }
    usleep_fast(2);
}

fn dsi_cmd(dt: u8, param: u32, wait_us: u32) {
    wr(DSI + 0x28, (param << 8) | (dt as u32));
    wr(DSI + 0x4C, 2);
    for _ in 0..512 { if (rd(DSI + 0x4C) & 2) == 0 { break; } }
    usleep_fast(wait_us);
}

fn dsi_read_vendor_id() -> u8 {
    wr(DSI + 0xFC, 0x0005_0204);
    for _ in 0..3 {
        let cnt = rd(DSI + 0x54) & 0x1F;
        for _ in 0..cnt { let _ = rd(DSI + 0x24); }
        dsi_cmd(0x37, 3, 0);
        dsi_cmd(0x06, 0x04, 0);
        wr(DSI + 0x3C, rd(DSI + 0x3C) | (1 << 3));
        for _ in 0..2048 { if (rd(DSI + 0x3C) & (1 << 3)) == 0 { break; } usleep_fast(50); }
        usleep_fast(5_000);
        let n = (rd(DSI + 0x54) & 0x1F).min(8);
        if n >= 3 {
            let (w0, _w1, w2) = (rd(DSI + 0x24), rd(DSI + 0x24), rd(DSI + 0x24));
            for _ in 3..n { let _ = rd(DSI + 0x24); }
            if (w0 & 0xFF) == 0x87 { return (w2 & 0xFF) as u8; }
        }
        usleep_fast(5_000);
    }
    0
}

const DC_INIT: &[(u16, u32)] = &[
    (0x0100, 0), (0x010C, 0x0454), (0x0104, 0x0100), (0x0104, 0x0001), (0x1200, 0),
    (0x100C, 0), (0x1010, 0), (0x00D8, 0x0005_0155), (0x0004, 0x0100), (0x00A0, 0x0109),
    (0x0104, 0x1F00), (0x0104, 0x001F), (0x0108, 0x00F0), (0x1C00, 0), (0x1C38, 0),
    (0x1844, 0xF0), (0x1848, 0x12A), (0x184C, 0), (0x1850, 0x198), (0x1854, 0x39B),
    (0x1858, 0x32F), (0x185C, 0x204), (0x1860, 0), (0x10C0, 8), (0x10BC, 0),
    (0x0C1C, 1 << 24), (0x0C24, 0), (0x1390, 0), (0x0C00, 0), (0x0104, 0x1F00),
    (0x0104, 0x001F), (0x1C58, 0x0100_00FF), (0x00C4, 0), (0x1008, 0), (0x00C8, 0),
    (0x0104, 0x1F00), (0x0104, 0x001F),
];
const DSI_RST0: &[(u16, u32)] = &[
    (0x28, 0), (0x30, 0), (0x34, 0), (0x38, 0), (0x6C, 0), (0x70, 0), (0x74, 0), (0x78, 0),
];
const DSI_RST1: &[(u16, u32)] = &[
    (0xCC, 0), (0x8C, 0), (0x94, 0), (0x9C, 0), (0xA4, 0), (0xAC, 0), (0xB4, 0),
    (0x90, 0), (0x98, 0), (0xA0, 0), (0xA8, 0), (0xB0, 0), (0xB8, 0), (0x40, 0),
];
const DSI_INIT: &[(u16, u32)] = &[
    (0x130, 0), (0x44, 24), (0x48, 480), (0x4C, 0), (0x68, 0), (0xD0, 0), (0xD4, 0),
    (0xD8, 0), (0xDC, 0), (0x13C, 0), (0xF0, 0x0607_0603), (0xF4, 0x040A_0E05),
    (0xF8, 0x0003_0109), (0xFC, 0x0019_0A14), (0x110, 0x2000_FFFF), (0x114, 0x0765_2000),
    (0x118, 0), (0x12C, 0), (0x2C, 1),
];
const DSI_LP: &[(u16, u32)] = &[
    (0x13C, 0), (0xF0, 0x0607_0603), (0xF4, 0x040A_0E05), (0xF8, 0x0003_0118),
    (0xFC, 0x0019_0A14), (0x110, 0x2000_FFFF), (0x114, 0x1343_2000), (0x118, 0),
    (0x3C, 0x0010_2003), (0x40, 0x31), (0x2C, 1), (0x48, 64), (0x4C, 0), (0x50, 0), (0x68, 0),
];
const JDI_DCS: &[(u16, u32)] = &[
    (0x28, 0x0439), (0x28, 0x9483_FFB9), (0x4C, 2), (0x28, 0xBD15), (0x4C, 2),
    (0x28, 0x1939), (0x28, 0xAAAA_AAD8), (0x28, 0xAAAA_AAEB), (0x28, 0xAAEB_AAAA),
    (0x28, 0xAAAA_AAAA), (0x28, 0xAAAA_AAEB), (0x28, 0xAAEB_AAAA), (0x28, 0xAA), (0x4C, 2),
    (0x28, 0x01BD15), (0x4C, 2), (0x28, 0x2739), (0x28, 0xFFFF_FFD8), (0x28, 0xFFFF_FFFF),
    (0x28, 0xFFFF_FFFF), (0x28, 0xFFFF_FFFF), (0x28, 0xFFFF_FFFF), (0x28, 0xFFFF_FFFF),
    (0x28, 0xFFFF_FFFF), (0x28, 0xFFFF_FFFF), (0x28, 0xFFFF_FFFF), (0x28, 0x00FF_FFFF), (0x4C, 2),
    (0x28, 0x02BD15), (0x4C, 2), (0x28, 0x0F39), (0x28, 0xFFFF_FFD8), (0x28, 0xFFFF_FFFF),
    (0x28, 0xFFFF_FFFF), (0x28, 0x00FF_FFFF), (0x4C, 2), (0x28, 0xBD15), (0x4C, 2),
    (0x28, 0x06D915), (0x4C, 2), (0x28, 0x0439), (0x28, 0xB9), (0x4C, 2),
];
const DSI_HS: &[(u16, u32)] = &[
    (0x13C, 0), (0xF0, 0x0607_0603), (0xF4, 0x040A_0E05), (0xF8, 0x0003_0172),
    (0xFC, 0x0019_0A14), (0x110, 0x2000_0A40), (0x114, 0x5A2F_2000), (0x118, 0),
    (0x8C, 0x4000_0208), (0x9C, 0x4000_0308), (0xAC, 0x4000_0308), (0x94, 0x4000_0308),
    (0xA4, 0x3F3B_2B08), (0xA8, 0x2CC), (0xB4, 0x3F3B_2B08), (0xB8, 0x2CC),
    (0xD0, 206 << 16), (0xD4, (2160 << 16) | 418), (0xD8, 400), (0xDC, 400), (0x3C, 0),
];
const DSI_HOST: &[(u16, u32)] = &[
    (0x4C, 0), (0x40, 0), (0x44, 6), (0x48, 480), (0x2C, 1),
    (0x40, 0x0010_3032), (0x3C, 0x33), (0x40, 0x0010_3032), (0x3C, 0x03), (0x3C, 0x23),
];
const DC_VIDEO: &[(u16, u32)] = &[
    (0x1014, 0), (0x1018, 1 << 16), (0x101C, (1 << 16) | 72), (0x1020, (9 << 16) | 72),
    (0x1028, (10 << 16) | 136), (0x1024, (1280 << 16) | 720), (0x10C4, (1 << 16) | 1),
    (0x0C0C, 0), (0x10C8, 5), (0x00C8, 1 << 5), (0x0104, 0x100), (0x0104, 1),
    (0x0104, 0x100), (0x0104, 1), (0x0000, 0x301), (0x0000, 0x301), (0x0104, 0x100), (0x0104, 1),
];

fn bringup_lcd_hw(fb_phys: u32) -> u8 {
    let t210 = ((rd(APB_MISC + 0x804) >> 4) & 0xF) < 2;
    i2c_write(I2C5, 0x3C, 0x23, 0xD0); // MAX77620 LDO0 1.2V DSI AVDD
    // Reset & enable HOST1X (PLLP/2.5) and DISP1/DSI/MIPI_CAL/DSIA_LP clocks cleanly
    wr(CAR + 0x300, 1 << 28); wr(CAR + 0x324, 1 << 28);
    wr(CAR + 0x180, (4 << 29) | 3); wr(CAR + 0x320, 1 << 28); usleep_fast(2); wr(CAR + 0x304, 1 << 28);
    wr(CAR + 0x30C, (1 << 24) | (1 << 16)); wr(CAR + 0x328, (1 << 24) | (1 << 16));
    wr(CAR + 0x304, 1 << 27); wr(CAR + 0x320, 1 << 27);
    wr(CAR + 0x284, 1 << 17); wr(CAR + 0x66C, 10);
    wr(CAR + 0x448, 1 << 19); wr(CAR + 0x620, 10);
    wr(PMC + 0x1B8, 1 << 30); wr(PMC + 0x1C0, 1 << 30);
    for o in [0x1D0u32, 0x1D4, 0x1FC, 0x200, 0x204] { wr(PINMUX + o, 0x04); }

    // Enable LCD ±5.4V boost rails via GPIO_I0 | GPIO_I1 (Switch 1 has no I2C TPS65132)
    wr(GPIO + 0x200, rd(GPIO + 0x200) | 3); wr(GPIO + 0x210, rd(GPIO + 0x210) | 3);
    wr(GPIO + 0x220, rd(GPIO + 0x220) | 3); usleep_fast(10_000);
    wr(GPIO + 0x504, rd(GPIO + 0x504) | 7); wr(GPIO + 0x514, rd(GPIO + 0x514) | 7);
    wr(GPIO + 0x524, (rd(GPIO + 0x524) & !7) | 2); // V0=LOW (PWM), V1=HIGH (BL_EN), V2=LOW (RST)

    wr(MIPI_CAL + 0x60, 0); wr(MIPI_CAL + 0x58, 0);
    if !t210 { wr(APB_MISC + 0xAC0, 0); }
    plld_enable(3, 20, true, t210);
    wr_seq(DC0, DC_INIT); wr_seq(DSI, DSI_RST0);
    wr(DSI + if t210 { 0x17C } else { 0x188 }, 0);
    wr_seq(DSI, DSI_RST1);
    if !t210 { for o in [0x13Cu32, 0x140, 0x144, 0x148, 0x14C, 0x150, 0x154] { wr(DSI + o, 0); } }
    wr_seq(DSI, DSI_INIT); usleep_fast(10);
    wr(DSI + 0x2C, 0); usleep_fast(10);
    wr_seq(DSI, DSI_LP); usleep_fast(10_000);
    wr(GPIO + 0x524, rd(GPIO + 0x524) | 4); usleep_fast(60_000);

    let vendor = dsi_read_vendor_id();
    match vendor {
        0x10 => { wr_seq(DSI, JDI_DCS); dsi_cmd(0x05, 0x11, 180_000); }
        0x20 | 0x30 => {
            dsi_cmd(0x05, 0x11, 180_000);
            wr(DSI + 0x28, 0x0439); wr(DSI + 0x28, 0x9483_FFB9); wr(DSI + 0x4C, 2); usleep_fast(5_000);
            wr(DSI + 0x28, 0x0739);
            wr(DSI + 0x28, if vendor == 0x20 { 0x7515_48B1 } else { 0x7111_48B1 });
            wr(DSI + 0x28, 0x0014_3209); wr(DSI + 0x4C, 2); usleep_fast(5_000);
        }
        _ => dsi_cmd(0x05, 0x11, 120_000),
    }
    dsi_cmd(0x05, 0x29, 20_000);
    plld_enable(1, 24, false, t210);
    wr_seq(DSI, DSI_HS); wr(DC0 + 0x10B8, 4); wr_seq(DSI, DSI_HOST); usleep_fast(10_000);

    for &(o, v) in &[(0x60u16, 0u32), (0x08, 0xF3F1_0000), (0x58, 0), (0x60, 0)] { wr(MIPI_CAL + o as u32, v); }
    for _ in 0..2 {
        wr(MIPI_CAL + 0x60, 0x10010); wr(MIPI_CAL + 0x5C, if t210 { 0x300 } else { 0 });
        if t210 {
            wr(DSI + 0x13C, 0); wr(DSI + 0x140, 0); wr(DSI + 0x144, 0x3333); wr(DSI + 0x148, 0);
            wr(MIPI_CAL + 0x38, 0x200200); wr(MIPI_CAL + 0x3C, 0x200200);
            wr(MIPI_CAL + 0x64, 0x200002); wr(MIPI_CAL + 0x68, 0x200002);
        } else {
            wr(DSI + 0x13C, 0); wr(DSI + 0x140, 0); wr(DSI + 0x144, 0);
            wr(DSI + 0x148, 0x77777); wr(DSI + 0x14C, 0x77777); wr(DSI + 0x150, 0x1111); wr(DSI + 0x154, 0);
            wr(MIPI_CAL + 0x38, 0x200006); wr(MIPI_CAL + 0x3C, 0x200006);
            wr(MIPI_CAL + 0x64, 0x260000); wr(MIPI_CAL + 0x68, 0x260000);
        }
        for o in [0x14u32, 0x18, 0x1C, 0x20, 0x24, 0x28, 0x40, 0x44, 0x68, 0x70, 0x74] { wr(MIPI_CAL + o, 0); }
        wr(MIPI_CAL + 0x00, 0x2A00_0001);
    }
    usleep_fast(10_000);
    wr_seq(DC0, DC_VIDEO);

    // Window A pitch linear 720x1280 BGRA32 @ fb_phys + LM36922/PWM0 backlight
    wr(DC0 + 0x0108, 1 << 4); wr(DC0 + 0x1C00, 0); wr(DC0 + 0x1008, 1 << 29);
    wr(DC0 + 0x1C0C, 0x0C); wr(DC0 + 0x1C10, 0); wr(DC0 + 0x1C1C, 0); wr(DC0 + 0x1C20, 0);
    wr(DC0 + 0x1C18, (1280 << 16) | (720 * 4)); wr(DC0 + 0x1C24, 0x1000_1000);
    wr(DC0 + 0x1C14, (1280 << 16) | 720); wr(DC0 + 0x1C28, ((720 * 2) << 16) | (720 * 4));
    wr(DC0 + 0x1C08, 0); wr(DC0 + 0x202C, 0); wr(DC0 + 0x2000, fb_phys);
    wr(DC0 + 0x2018, 0); wr(DC0 + 0x2020, 0); wr(DC0 + 0x1C00, 1 << 30);
    wr(DC0 + 0x00C8, 1 << 5); wr(DC0 + 0x0104, 0x0300); wr(DC0 + 0x0104, 0x0003);

    // Enable PWM0 backlight cleanly (relax BPMP SCLK around APB PWM clock enable; never touch MAX17050 0x36!)
    let saved_sclk = rd(CAR + 0x028);
    wr(CAR + 0x028, 0x2000_4444);
    wr(CAR + 0x300, 1 << 17); wr(CAR + 0x324, 1 << 17);
    wr(CAR + 0x110, (6 << 29) | 4); wr(CAR + 0x320, 1 << 17); usleep_fast(2); wr(CAR + 0x304, 1 << 17);
    wr(CAR + 0x028, saved_sclk);
    wr(PWM + 0x00, 1 << 31);
    wr(PINMUX + 0x1FC, (rd(PINMUX + 0x1FC) & !3) | 1);
    usleep_fast(2);
    wr(GPIO + 0x504, rd(GPIO + 0x504) & !1);
    usleep_fast(35_000);
    wr(PWM + 0x00, (1 << 31) | (180 << 16));
    vendor
}

fn flush_bpmp_cache() {
    if (rd(BPMP_CACHE) & 1) != 0 {
        wr(BPMP_CACHE + 0x28, 9);
        for _ in 0..4096 { if (rd(BPMP_CACHE + 0x28) & 1) == 0 { break; } }
    }
}

// Compact 5x7 printable ASCII font (0x20..=0x7E, 5 columns per glyph, bit0=top..bit6=bottom)
static FONT_5X7: [[u8; 5]; 95] = [
    [0x00,0x00,0x00,0x00,0x00],[0x00,0x00,0x5F,0x00,0x00],[0x00,0x07,0x00,0x07,0x00],[0x14,0x7F,0x14,0x7F,0x14],
    [0x24,0x2A,0x7F,0x2A,0x12],[0x23,0x13,0x08,0x64,0x62],[0x36,0x49,0x55,0x22,0x50],[0x00,0x05,0x03,0x00,0x00],
    [0x00,0x1C,0x22,0x41,0x00],[0x00,0x41,0x22,0x1C,0x00],[0x14,0x08,0x3E,0x08,0x14],[0x08,0x08,0x3E,0x08,0x08],
    [0x00,0x50,0x30,0x00,0x00],[0x08,0x08,0x08,0x08,0x08],[0x00,0x60,0x60,0x00,0x00],[0x20,0x10,0x08,0x04,0x02],
    [0x3E,0x51,0x49,0x45,0x3E],[0x00,0x42,0x7F,0x40,0x00],[0x42,0x61,0x51,0x49,0x46],[0x21,0x41,0x45,0x4B,0x31],
    [0x18,0x14,0x12,0x7F,0x10],[0x27,0x45,0x45,0x45,0x39],[0x3C,0x4A,0x49,0x49,0x30],[0x01,0x71,0x09,0x05,0x03],
    [0x36,0x49,0x49,0x49,0x36],[0x06,0x49,0x49,0x29,0x1E],[0x00,0x36,0x36,0x00,0x00],[0x00,0x56,0x36,0x00,0x00],
    [0x08,0x14,0x22,0x41,0x00],[0x14,0x14,0x14,0x14,0x14],[0x00,0x41,0x22,0x14,0x08],[0x02,0x01,0x51,0x09,0x06],
    [0x32,0x49,0x79,0x41,0x3E],[0x7E,0x11,0x11,0x11,0x7E],[0x7F,0x49,0x49,0x49,0x36],[0x3E,0x41,0x41,0x41,0x22],
    [0x7F,0x41,0x41,0x22,0x1C],[0x7F,0x49,0x49,0x49,0x41],[0x7F,0x09,0x09,0x09,0x01],[0x3E,0x41,0x49,0x49,0x7A],
    [0x7F,0x08,0x08,0x08,0x7F],[0x00,0x41,0x7F,0x41,0x00],[0x20,0x40,0x41,0x3F,0x01],[0x7F,0x08,0x14,0x22,0x41],
    [0x7F,0x40,0x40,0x40,0x40],[0x7F,0x02,0x0C,0x02,0x7F],[0x7F,0x04,0x08,0x10,0x7F],[0x3E,0x41,0x41,0x41,0x3E],
    [0x7F,0x09,0x09,0x09,0x06],[0x3E,0x41,0x51,0x21,0x5E],[0x7F,0x09,0x19,0x29,0x46],[0x46,0x49,0x49,0x49,0x31],
    [0x01,0x01,0x7F,0x01,0x01],[0x3F,0x40,0x40,0x40,0x3F],[0x1F,0x20,0x40,0x20,0x1F],[0x3F,0x40,0x38,0x40,0x3F],
    [0x63,0x14,0x08,0x14,0x63],[0x07,0x08,0x70,0x08,0x07],[0x61,0x51,0x49,0x45,0x43],[0x00,0x7F,0x41,0x41,0x00],
    [0x02,0x04,0x08,0x10,0x20],[0x00,0x41,0x41,0x7F,0x00],[0x04,0x02,0x01,0x02,0x04],[0x40,0x40,0x40,0x40,0x40],
    [0x00,0x01,0x02,0x04,0x00],[0x20,0x54,0x54,0x54,0x78],[0x7F,0x48,0x44,0x44,0x38],[0x38,0x44,0x44,0x44,0x20],
    [0x38,0x44,0x44,0x48,0x7F],[0x38,0x54,0x54,0x54,0x18],[0x08,0x7E,0x09,0x01,0x02],[0x0C,0x52,0x52,0x52,0x3E],
    [0x7F,0x08,0x04,0x04,0x78],[0x00,0x44,0x7D,0x40,0x00],[0x20,0x40,0x44,0x3D,0x00],[0x7F,0x10,0x28,0x44,0x00],
    [0x00,0x41,0x7F,0x40,0x00],[0x7C,0x04,0x18,0x04,0x78],[0x7C,0x08,0x04,0x04,0x78],[0x38,0x44,0x44,0x44,0x38],
    [0x7C,0x14,0x14,0x14,0x08],[0x08,0x14,0x14,0x18,0x7C],[0x7C,0x08,0x04,0x04,0x08],[0x48,0x54,0x54,0x54,0x20],
    [0x04,0x3F,0x44,0x40,0x20],[0x3C,0x40,0x40,0x20,0x7C],[0x1C,0x20,0x40,0x20,0x1C],[0x3C,0x40,0x30,0x40,0x3C],
    [0x44,0x28,0x10,0x28,0x44],[0x0C,0x50,0x50,0x50,0x3C],[0x44,0x64,0x54,0x4C,0x44],[0x00,0x08,0x36,0x41,0x00],
    [0x00,0x00,0x7F,0x00,0x00],[0x00,0x41,0x36,0x08,0x00],[0x10,0x08,0x08,0x10,0x08],
];

fn fill_rect(fb: u32, lx: usize, ly: usize, w: usize, h: usize, color: u32) {
    let ptr = fb as *mut u32;
    let (x1, y1) = ((lx + w).min(LOG_W), (ly + h).min(LOG_H));
    for x in lx..x1 {
        let base = x * PHYS_W;
        for y in ly..y1 { unsafe { write_volatile(ptr.add(base + (PHYS_W - 1 - y)), color) }; }
    }
}

fn draw_char(fb: u32, lx: usize, ly: usize, ch: u8, fg: u32, bg: u32) {
    let idx = if ch >= 0x20 && ch <= 0x7E { (ch - 0x20) as usize } else { (b'?' - 0x20) as usize };
    let cols = &FONT_5X7[idx];
    let ptr = fb as *mut u32;
    for cx in 0..5usize {
        let bits = cols[cx];
        for cy in 0..7usize {
            let color = if (bits & (1 << cy)) != 0 { fg } else { bg };
            let (bx, by) = (lx + cx * 2, ly + cy * 2);
            for dx in 0..2usize {
                let row = (bx + dx) * PHYS_W;
                for dy in 0..2usize {
                    unsafe { write_volatile(ptr.add(row + (PHYS_W - 1 - (by + dy))), color) };
                }
            }
        }
    }
}

fn draw_banner_bar(fb: u32, title: &str, bg: u32, fg: u32) {
    fill_rect(fb, 0, 0, LOG_W, HDR_H, bg);
    fill_rect(fb, 0, HDR_H - 2, LOG_W, 2, fg);
    let mut x = MARGIN_X;
    for &b in title.as_bytes() {
        if x + CELL_W > LOG_W - MARGIN_X { break; }
        draw_char(fb, x, 14, b, fg, bg);
        x += CELL_W;
    }
}

fn puts_colored(s: &str, fg: u32) {
    let fb = unsafe { ACTIVE_FB };
    if fb == 0 { return; }
    for &b in s.as_bytes() {
        unsafe {
            match b {
                b'\r' => CUR_COL = 0,
                b'\n' => {
                    CUR_COL = 0;
                    if CUR_ROW + 1 < MAX_ROWS { CUR_ROW += 1; } else {
                        fill_rect(fb, 0, TEXT_Y0, LOG_W, LOG_H - TEXT_Y0, BG_NAVY);
                        CUR_ROW = 0;
                    }
                }
                _ => {
                    if CUR_COL >= MAX_COLS {
                        CUR_COL = 0;
                        if CUR_ROW + 1 < MAX_ROWS { CUR_ROW += 1; } else { CUR_ROW = 0; }
                    }
                    draw_char(fb, MARGIN_X + CUR_COL * CELL_W, TEXT_Y0 + CUR_ROW * CELL_H, b, fg, BG_NAVY);
                    CUR_COL += 1;
                }
            }
        }
    }
    flush_bpmp_cache();
}

/// Initializes Switch 1 LCD hardware (`PLLD`/`MIPI_CAL`/`TPS65132`/`DSI`/`DC0`/`PWM0`),
/// clears `fb_phys` (`0xC000_0000`) to DinoForge navy, and displays the Stage-0 banner.
pub fn init_and_banner(fb_phys: u32) {
    if fb_phys == 0 { return; }
    let vendor = bringup_lcd_hw(fb_phys);
    let ptr = fb_phys as *mut u32;
    for i in 0..(PHYS_W * PHYS_H) { unsafe { write_volatile(ptr.add(i), BG_NAVY) }; }
    unsafe { ACTIVE_FB = fb_phys; CUR_COL = 0; CUR_ROW = 0; }
    draw_banner_bar(fb_phys, "DinoForgeOS BPMP Stage-0  |  Nintendo Switch 1 (Tegra X1)", HDR_BG, FG_CYAN);
    let panel_name = match vendor {
        0x10 => "JDI 6.2\" 720p", 0x20 => "Innolux 6.2\" 720p",
        0x30 => "AUO 6.2\" 720p", _ => "MIPI-DSI 720x1280",
    };
    puts_colored("[DINOBOOT-BPMP] LCD online: ", FG_CYAN);
    puts_colored(panel_name, FG_WHITE);
    puts_colored("\n", FG_WHITE);
}

/// Renders ASCII status text onto the landscape `1280×720` framebuffer console.
pub fn puts(s: &str) { puts_colored(s, FG_WHITE); }

/// Prints a fixed-width hexadecimal value without allocation during early boot.
pub fn put_hex32(value: u32) {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut digits = [b'0'; 8];
    for (i, digit) in digits.iter_mut().enumerate() {
        *digit = HEX[((value >> ((7 - i) * 4)) & 0xF) as usize];
    }
    // Every byte above is selected from the ASCII hexadecimal alphabet.
    puts(unsafe { core::str::from_utf8_unchecked(&digits) });
}

/// Paints a bright-red fatal banner and prints the failure stage + reason on screen.
pub fn fatal_banner(stage: &str, err: &str) {
    let fb = unsafe { ACTIVE_FB };
    if fb == 0 { return; }
    draw_banner_bar(fb, "FATAL BOOT ERROR  |  DinoForgeOS BPMP Stage-0", FATAL_BG, FG_WHITE);
    puts_colored("\n[FATAL] STAGE: ", FG_YELLOW); puts_colored(stage, FG_WHITE);
    puts_colored("\n[FATAL] ERROR: ", FG_YELLOW); puts_colored(err, FG_WHITE);
    puts_colored("\n[FATAL] RCM recovery scratch marked; halting BPMP.\n", FG_CYAN);
}
