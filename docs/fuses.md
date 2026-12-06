# ATmega8 / ATmega8A fuse settings — MDCC Type S/C

These are the **historical values provided by the MDCC developer**.
They are recorded in `platformio.ini`, but have **not** been confirmed
by reading back fuse bytes from a physical device in this update.

| Item | Configured value |
| --- | --- |
| MCU | ATmega8 / ATmega8A |
| Target firmware | MDCC Type S/C (Type L is not built) |
| Clock | External 16 MHz crystal, Q1 in `mdcc-pcb` schematic |
| Low fuse (LFUSE) | `0xDF` |
| High fuse (HFUSE) | `0xCB` |
| Extended fuse | Not applicable to ATmega8/ATmega8A |

## Decode of the recorded values

An AVR fuse bit is **programmed when its value is 0**.

### Low fuse `0xDF` (binary `11011111`)

| Field | Bit(s) | Value | Meaning |
| --- | --- | --- | --- |
| BODLEVEL | 7 | 1 | Brown-out threshold selection (irrelevant with BOD disabled) |
| BODEN | 6 | 1 | Brown-out detector disabled |
| SUT1:SUT0 | 5:4 | 01 | 16K clock startup cycles, no additional reset delay with CKSEL0=1 |
| CKSEL3:CKSEL0 | 3:0 | 1111 | External high-frequency crystal oscillator |

**Note:** This startup option is labelled for BOD-enabled operation in
the ATmega8 datasheet, while the actual recorded `BODEN` bit disables
BOD. The combination may be intentional on existing MDCC devices, but
its suitability should be verified before producing new boards.

### High fuse `0xCB` (binary `11001011`)

| Field | Bit | Value | Meaning |
| --- | --- | --- | --- |
| RSTDISBL | 7 | 1 | RESET pin enabled |
| WDTON | 6 | 1 | Watchdog controlled by firmware |
| SPIEN | 5 | 0 | Serial ISP programming enabled |
| CKOPT | 4 | 0 | Oscillator mode with CKOPT programmed |
| EESAVE | 3 | 1 | EEPROM not retained on chip erase |
| BOOTSZ1:BOOTSZ0 | 2:1 | 01 | Boot section size selection (not used by current firmware) |
| BOOTRST | 0 | 1 | Reset vector points to the main application |

## Possible alternative — *not configured*

Changing the low fuse to `0xFF` would change SUT1:SUT0 from `01`
to `11` and select a startup delay of 16K clock cycles plus about
65 ms after reset for this clock mode. It is a candidate for testing
when power ramps slowly; **`0xFF` is not a validated MDCC setting
and is not in the build configuration.**

Do not change fuse settings as a side effect of a build-system update.

## Programming precautions

- `pio run -e mdcc` compiles the firmware; it does **not** program fuses.
- `pio run -e mdcc -t upload` follows the existing custom flash-only
  AVRDUDE command; it does **not** contain fuse writes.
- GitHub Actions only compiles and packages the HEX file.
- PlatformIO also offers an **explicit** `fuses` target, but the
  project uses a custom ArduinoISP upload command. Do not rely on that
  target without separately verifying programmer/AVRDUDE arguments.
- Before intentionally writing fuse bits, record the current values
  directly from the chip; confirm the fitted external crystal,
  voltage, target MCU, programmer and ISP connectivity. A wrong clock
  selection or disabled RESET/SPIEN can make ordinary ISP access fail.
- Confirm startup, reconnect behaviour and watchdog operation on
  **tested** MDCC hardware. The February 2024 PCB revision is not
  yet hardware-validated.

## References

- [Microchip ATmega8A fuse-bit reference](https://onlinedocs.microchip.com/oxy/GUID-80B1922D-872B-40C8-A8A5-0CBE009FD908-en-US-3/GUID-047B8FDD-0A0F-47B2-920E-2F1D219E8F23.html)
- [PlatformIO Atmel AVR fuse programming](https://docs.platformio.org/en/latest/platforms/atmelavr.html#fuses-programming)
- [MDCC PCB schematic](https://github.com/iodumdev/mdcc-pcb/blob/master/mdcc.kicad_sch)
