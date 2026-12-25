//! An ATmega328P driving a flattened Litz board.
//!
//! The board in these tests is the ESP32-S3 DevKitC manifest used purely as a
//! numbered header: its `GPIO0..GPIO13` and `GPIO14..GPIO19` rows are the
//! Uno's `D0..D13` and `A0..A5`. No Uno manifest exists in the catalog yet, and
//! the adapter only cares about the numeric header pin anyway.
//!
//! Every firmware is hand-assembled words, the same way the peripheral tests
//! build theirs, so the crate needs no toolchain to prove the bridge.

use std::cell::RefCell;
use std::rc::Rc;

use litz_avr::Atmega328p;
use litz_avr::peripherals::addr;
use litz_board::{Board, Chip, FlatBoard, I2cDevice, ImageKind};
use litz_catalog::Registry;
use litz_core::{Drive, Level, PartState};
use litz_diagram::Circuit;

// -- a tiny assembler ------------------------------------------------------

/// `ldi Rd, K` for `d` in 16..=31.
fn ldi(d: u8, k: u8) -> u16 {
    debug_assert!((16..=31).contains(&d));
    0xe000 | ((u16::from(k) & 0x00f0) << 4) | ((u16::from(d) - 16) << 4) | (u16::from(k) & 0x000f)
}

/// `in Rd, A`, the low-I/O load.
fn in_from(d: u8, io: u16) -> u16 {
    debug_assert!(io < 0x40);
    0xb000 | ((io & 0x30) << 5) | (u16::from(d) << 4) | (io & 0x0f)
}

/// `sbi A, b`, set a bit in the low I/O space. `address` is the data-space
/// address the peripheral table uses.
fn sbi(address: u16, bit: u8) -> u16 {
    0x9a00 | (((address - 0x20) & 0x1f) << 3) | u16::from(bit)
}

/// `sbrc Rr, b`, skip the next word when the bit is clear.
fn sbrc(r: u8, bit: u8) -> u16 {
    0xfc00 | (u16::from(r) << 4) | u16::from(bit)
}

/// `sbrs Rr, b`, skip the next word when the bit is set.
fn sbrs(r: u8, bit: u8) -> u16 {
    0xfe00 | (u16::from(r) << 4) | u16::from(bit)
}

/// `rjmp` with a word offset from the following instruction.
fn rjmp(offset: i16) -> u16 {
    0xc000 | ((offset as u16) & 0x0fff)
}

const RJMP_SELF: u16 = 0xcfff;

/// `lds Rd, k`, the two-word absolute load.
fn lds(d: u8, k: u16) -> [u16; 2] {
    [0x9000 | (u16::from(d) << 4), k]
}

/// `sts k, Rr`, the two-word absolute store.
fn sts(r: u8, k: u16) -> [u16; 2] {
    [0x9200 | (u16::from(r) << 4), k]
}

// -- fixtures --------------------------------------------------------------

fn flat_board(diagram: &str) -> Board {
    let circuit = Circuit::from_json(diagram).unwrap();
    let registry = Registry::builtin();
    Board::new(FlatBoard::build(&circuit, &registry).unwrap()).unwrap()
}

fn chip_on(diagram: &str) -> Atmega328p {
    Atmega328p::new().with_board(flat_board(diagram))
}

/// Load words at the reset vector and boot.
fn boot(chip: &mut Atmega328p, program: &[u16]) {
    let mut image = Vec::with_capacity(program.len() * 2);
    for word in program {
        image.extend_from_slice(&word.to_le_bytes());
    }
    chip.load_image(ImageKind::Firmware, 0, &image).unwrap();
    chip.boot().unwrap();
}

fn word_at(chip: &Atmega328p, offset: usize) -> u16 {
    let sram = chip.machine().sram();
    u16::from_le_bytes([sram[offset], sram[offset + 1]])
}

/// A numbered-header development board plus the parts a test wires to it.
fn diagram(connections: &[&str], parts: &[&str]) -> String {
    [
        r#"{"version":1,"parts":[{"id":"uno","type":"board-esp32-s3-devkitc-1","attrs":{}}"#,
        if parts.is_empty() { "" } else { "," },
        &parts.join(","),
        r#"],"connections":["#,
        &connections.join(","),
        "]}",
    ]
    .concat()
}

// -- tests -----------------------------------------------------------------

#[test]
fn a_blink_program_lights_the_boards_led() {
    // D13 (PB5) -> 220 ohm -> LED -> GND, the Uno's onboard LED circuit.
    let mut chip = chip_on(&diagram(
        &[
            r#"["uno:GPIO13","r1:1","",[]]"#,
            r#"["r1:2","led1:A","",[]]"#,
            r#"["led1:C","uno:GND.1","",[]]"#,
        ],
        &[
            r#"{"id":"r1","type":"litz-resistor","attrs":{"value":"220"}}"#,
            r#"{"id":"led1","type":"litz-led","attrs":{"color":"green"}}"#,
        ],
    ));

    // sbi DDRB,5 ; sbi PORTB,5 ; rjmp .
    boot(
        &mut chip,
        &[sbi(addr::DDRB, 5), sbi(addr::PORTB, 5), RJMP_SELF],
    );
    assert_eq!(chip.state("led1"), Some(PartState::Led { lit: false }));

    let result = chip.run(100);
    assert_eq!(result.stop, litz_board::Stop::Budget);

    assert_eq!(
        chip.state("led1"),
        Some(PartState::Led { lit: true }),
        "PB5/D13 drives the LED high through its resistor"
    );
    assert!(chip.conflicts().is_empty(), "{:?}", chip.conflicts());
}

#[test]
fn a_button_on_d2_reaches_pinb() {
    // D2 (PD2) is pulled up by r1 and shorted to ground when btn1 is pressed.
    let mut chip = chip_on(&diagram(
        &[
            r#"["uno:3V3","r1:1","",[]]"#,
            r#"["r1:2","uno:GPIO2","",[]]"#,
            r#"["uno:GPIO2","btn1:1.l","",[]]"#,
            r#"["btn1:2.l","uno:GND.1","",[]]"#,
        ],
        &[
            r#"{"id":"r1","type":"litz-resistor","attrs":{"value":"10000"}}"#,
            r#"{"id":"btn1","type":"litz-pushbutton","attrs":{}}"#,
        ],
    ));

    // poll: in r16, PIND ; sbrc r16,2 ; rjmp poll
    //       ldi r17,1 ; sts 0x0100,r17 ; rjmp .
    let program = [
        in_from(16, addr::PIND - 0x20),
        sbrc(16, 2),
        rjmp(-3),
        ldi(17, 1),
        sts(17, 0x0100)[0],
        sts(17, 0x0100)[1],
        RJMP_SELF,
    ];
    boot(&mut chip, &program);

    // The pull-up holds D2 high, so the loop never falls through the branch.
    chip.run(200);
    assert_eq!(word_at(&chip, 0), 0, "D2 reads high before the press");

    assert!(chip.press("btn1", true), "the button takes a press");
    chip.run(400);
    assert_eq!(
        word_at(&chip, 0),
        1,
        "PD2 went low and the firmware stored its marker"
    );
    assert_eq!(
        chip.state("btn1"),
        Some(PartState::Button { pressed: true })
    );
}

#[test]
fn an_analog_pin_reads_the_boards_solved_voltage() {
    // A0 is GPIO14. The knob is at 100 %, so its wiper is the 3.3 V rail.
    let mut chip = chip_on(&diagram(
        &[
            r#"["uno:GND.1","pot1:1","",[]]"#,
            r#"["pot1:2","uno:GPIO14","",[]]"#,
            r#"["pot1:3","uno:3V3","",[]]"#,
        ],
        &[r#"{"id":"pot1","type":"litz-potentiometer","attrs":{"value":"100"}}"#],
    ));
    // The board solves the divider; the adapter publishes it as microvolts.
    chip.board().unwrap().borrow_mut().set_analog(true);
    chip.machine_mut().set_analog_reference(3_300_000);

    // ADMUX = AVcc | ADC0 ; ADCSRA = ADEN | ADSC | /128 ; poll ; read.
    let mut program = vec![ldi(16, 0x40)];
    program.extend_from_slice(&sts(16, addr::ADMUX));
    program.push(ldi(16, 0xc7));
    program.extend_from_slice(&sts(16, addr::ADCSRA));
    let poll = program.len();
    program.extend_from_slice(&lds(17, addr::ADCSRA));
    program.push(sbrc(17, 6));
    program.push(rjmp((poll as i16) - (program.len() as i16 + 1)));
    program.extend_from_slice(&lds(18, addr::ADCL));
    program.extend_from_slice(&lds(19, addr::ADCH));
    program.extend_from_slice(&sts(18, 0x0100));
    program.extend_from_slice(&sts(19, 0x0101));
    program.push(RJMP_SELF);
    boot(&mut chip, &program);

    chip.run(5_000);

    assert_eq!(
        word_at(&chip, 0),
        1023,
        "3.3 V at the A0 pad is full scale against a 3.3 V reference"
    );
}

/// An I²C target that records the bytes a controller writes.
struct Recorder {
    seen: Rc<RefCell<Vec<u8>>>,
}

impl I2cDevice for Recorder {
    fn connect(&mut self, _read: bool) {}

    fn read(&mut self) -> u8 {
        0xff
    }

    fn write(&mut self, byte: u8) -> bool {
        self.seen.borrow_mut().push(byte);
        true
    }

    fn stop(&mut self) {}
}

#[test]
fn an_i2c_write_from_firmware_reaches_a_board_device() {
    let mut chip = chip_on(&diagram(&[], &[]));
    let seen = Rc::new(RefCell::new(Vec::new()));
    chip.board()
        .unwrap()
        .borrow_mut()
        .buses_mut()
        .i2c_mut(0, 0)
        .attach(
            0x42,
            Box::new(Recorder {
                seen: Rc::clone(&seen),
            }),
        )
        .unwrap();

    // Wire write to 0x42: START, SLA+W, 'h', 'i', STOP. Each strobe needs a
    // TWINT poll, since a byte occupies its nine SCL periods.
    fn twcr_write(program: &mut Vec<u16>, value: u8) {
        program.push(ldi(16, value));
        program.extend_from_slice(&sts(16, addr::TWCR));
    }
    fn twi_wait(program: &mut Vec<u16>) {
        let poll = program.len();
        program.extend_from_slice(&lds(17, addr::TWCR));
        program.push(sbrs(17, 7));
        program.push(rjmp((poll as i16) - (program.len() as i16 + 1)));
    }

    let mut program = Vec::new();
    twcr_write(&mut program, 0xa4); // TWINT | TWSTA | TWEN
    twi_wait(&mut program);
    program.push(ldi(16, 0x84)); // SLA+W, address 0x42
    program.extend_from_slice(&sts(16, addr::TWDR));
    twcr_write(&mut program, 0x84); // TWINT | TWEN
    twi_wait(&mut program);
    for &byte in b"hi" {
        program.push(ldi(16, byte));
        program.extend_from_slice(&sts(16, addr::TWDR));
        twcr_write(&mut program, 0x84);
        twi_wait(&mut program);
    }
    twcr_write(&mut program, 0x94); // TWINT | TWSTO | TWEN
    program.push(RJMP_SELF);
    boot(&mut chip, &program);

    // Five SCL periods' worth of bytes at the default 16-cycle period.
    chip.run(3_000);

    assert_eq!(
        seen.borrow().as_slice(),
        b"hi",
        "the board's device at 0x42 received the bytes the firmware sent"
    );
}

#[test]
fn the_twi_clock_the_sketch_programmed_reaches_the_board() {
    let mut chip = chip_on(&diagram(&[], &[]));
    chip.board()
        .unwrap()
        .borrow_mut()
        .buses_mut()
        .i2c_mut(0, 0)
        .attach(0x42, Box::new(NullDevice))
        .unwrap();

    // TWBR = 12, TWPS = 0: 16 MHz / (16 + 2 * 12) = 400 kHz.
    let mut program = Vec::new();
    program.push(ldi(16, 12));
    program.extend_from_slice(&sts(16, addr::TWBR));
    program.push(ldi(16, 0));
    program.extend_from_slice(&sts(16, addr::TWSR));
    program.push(ldi(16, 0xa4)); // TWINT | TWSTA | TWEN
    program.extend_from_slice(&sts(16, addr::TWCR));
    let poll = program.len();
    program.extend_from_slice(&lds(17, addr::TWCR));
    program.push(sbrs(17, 7));
    program.push(rjmp((poll as i16) - (program.len() as i16 + 1)));
    program.push(ldi(16, 0x84)); // SLA+W, address 0x42
    program.extend_from_slice(&sts(16, addr::TWDR));
    program.push(ldi(16, 0x84)); // TWINT | TWEN
    program.extend_from_slice(&sts(16, addr::TWCR));
    program.push(ldi(16, b'x'));
    program.extend_from_slice(&sts(16, addr::TWDR));
    program.push(ldi(16, 0x84));
    program.extend_from_slice(&sts(16, addr::TWCR));
    program.push(ldi(16, 0x94)); // TWINT | TWSTO | TWEN
    program.extend_from_slice(&sts(16, addr::TWCR));
    program.push(RJMP_SELF);
    boot(&mut chip, &program);

    chip.run(3_000);

    assert_eq!(
        chip.board().unwrap().borrow().i2c_hz(0, 0),
        400_000,
        "the board records the SCL rate TWBR asked for"
    );
}

/// A device that accepts writes and answers every read with zero.
struct NullDevice;

impl I2cDevice for NullDevice {
    fn connect(&mut self, _selected: bool) {}

    fn read(&mut self) -> u8 {
        0
    }

    fn write(&mut self, _byte: u8) -> bool {
        true
    }

    fn stop(&mut self) {}
}

#[test]
fn the_spi_clock_the_sketch_programmed_reaches_the_board() {
    let mut chip = chip_on(&diagram(&[], &[]));

    // SPCR = SPE | MSTR | SPR1:0 = 0 and SPSR.SPI2X = 1: 16 MHz / 2.
    let mut program = Vec::new();
    program.push(ldi(16, 0x50));
    program.extend_from_slice(&sts(16, addr::SPCR));
    program.push(ldi(16, 0x01));
    program.extend_from_slice(&sts(16, addr::SPSR));
    program.push(ldi(16, 0x5a));
    program.extend_from_slice(&sts(16, addr::SPDR));
    program.push(RJMP_SELF);
    boot(&mut chip, &program);

    chip.run(400);

    assert_eq!(
        chip.board().unwrap().borrow().spi_hz(0, 0),
        8_000_000,
        "the board records the SCK rate SPCR/SPSR asked for"
    );
}

#[test]
fn a_sensor_event_on_the_board_reaches_the_cpu() {
    // TRIG on D4, ECHO on D13 (PB5). The HC-SR04 raises ECHO 50 us after the
    // trigger falls, on the board's own clock.
    let mut chip = chip_on(&diagram(
        &[
            r#"["uno:GPIO4","sonar:TRIG","",[]]"#,
            r#"["uno:GPIO13","sonar:ECHO","",[]]"#,
            r#"["sonar:VCC","uno:3V3","",[]]"#,
            r#"["sonar:GND","uno:GND.1","",[]]"#,
        ],
        &[r#"{"id":"sonar","type":"litz-hc-sr04","attrs":{"distance":100.0}}"#],
    ));
    {
        let shared = chip.board().unwrap().clone();
        let mut board = shared.borrow_mut();
        board.set_chip_output(4, Drive::strong(Level::High), 0);
        board.set_chip_output(4, Drive::strong(Level::Low), 20_000);
        assert_eq!(
            board.next_event(),
            Some(70_000),
            "echo is 50 us after the fall"
        );
    }

    // poll: in r16, PINB ; sbrs r16,5 ; rjmp poll
    //       ldi r17,1 ; sts 0x0100,r17 ; rjmp .
    let program = [
        in_from(16, addr::PINB - 0x20),
        sbrs(16, 5),
        rjmp(-3),
        ldi(17, 1),
        sts(17, 0x0100)[0],
        sts(17, 0x0100)[1],
        RJMP_SELF,
    ];
    boot(&mut chip, &program);

    chip.run(10_000);

    assert_eq!(
        word_at(&chip, 0),
        1,
        "the board advanced to its 70 us event and PB5 went high before the budget ended"
    );
}

// -- pads: pull-ups, direction changes and edge times ----------------------

/// `cbi A, b`, clear a bit in the low I/O space.
fn cbi(address: u16, bit: u8) -> u16 {
    0x9800 | (((address - 0x20) & 0x1f) << 3) | u16::from(bit)
}

/// Spin for `4 * count` cycles: `ldi` pair, then `sbiw r24, 1 ; brne .-4`.
fn delay(count: u16) -> [u16; 4] {
    let [low, high] = count.to_le_bytes();
    [ldi(24, low), ldi(25, high), 0x9701, 0xf7f1]
}

/// Copy `PIND` into the first SRAM byte forever.
fn mirror_pind() -> Vec<u16> {
    let mut program = vec![in_from(16, addr::PIND - 0x20)];
    program.extend_from_slice(&sts(16, 0x0100));
    program.push(rjmp(-4));
    program
}

/// `pinMode(2, INPUT_PULLUP)`, then [`mirror_pind`].
fn pulled_up_mirror() -> Vec<u16> {
    let mut program = vec![sbi(addr::PORTD, 2)];
    program.extend(mirror_pind());
    program
}

fn pd2(chip: &Atmega328p) -> bool {
    chip.machine().sram()[0] & (1 << 2) != 0
}

/// A button straight from D2 to ground, with no resistor anywhere.
fn bare_button() -> String {
    diagram(
        &[
            r#"["uno:GPIO2","btn1:1.l","",[]]"#,
            r#"["btn1:2.l","uno:GND.1","",[]]"#,
        ],
        &[r#"{"id":"btn1","type":"litz-pushbutton","attrs":{}}"#],
    )
}

#[test]
fn an_internal_pull_up_reads_high_on_an_unconnected_pin() {
    let mut chip = chip_on(&diagram(&[], &[]));
    boot(&mut chip, &pulled_up_mirror());
    chip.run(100);
    assert!(pd2(&chip));
}

#[test]
fn a_button_to_ground_works_with_the_internal_pull_up() {
    let mut chip = chip_on(&bare_button());
    boot(&mut chip, &pulled_up_mirror());

    chip.run(100);
    assert!(pd2(&chip), "released");

    for round in 0..2 {
        chip.press("btn1", true);
        chip.run(100);
        assert!(!pd2(&chip), "pressed, round {round}");

        chip.press("btn1", false);
        chip.run(100);
        assert!(pd2(&chip), "released again, round {round}");
    }
    assert!(chip.conflicts().is_empty(), "{:?}", chip.conflicts());
}

#[test]
fn mcucr_pud_switches_the_pull_ups_off() {
    // MCUCR.PUD is bit 4 of data address 0x55 on the ATmega328P.
    let mut program = vec![ldi(16, 0x10)];
    program.extend_from_slice(&sts(16, 0x55));
    program.extend(pulled_up_mirror());
    let mut chip = chip_on(&diagram(&[], &[]));
    boot(&mut chip, &program);
    chip.run(100);
    assert!(!pd2(&chip));
}

#[test]
fn an_output_turned_into_an_input_lets_go_of_its_pin() {
    let diagram = diagram(
        &[
            r#"["uno:GPIO2","led1:A","",[]]"#,
            r#"["led1:C","uno:GND.1","",[]]"#,
        ],
        &[r#"{"id":"led1","type":"litz-led","attrs":{}}"#],
    );
    // OUTPUT HIGH, wait, then INPUT with the latch cleared.
    let mut program = vec![sbi(addr::DDRD, 2), sbi(addr::PORTD, 2)];
    program.extend_from_slice(&delay(100));
    program.extend_from_slice(&[cbi(addr::DDRD, 2), cbi(addr::PORTD, 2), RJMP_SELF]);
    let mut chip = chip_on(&diagram);
    boot(&mut chip, &program);

    chip.run(100);
    assert_eq!(chip.state("led1"), Some(PartState::Led { lit: true }));
    chip.run(1_000);
    assert_eq!(chip.state("led1"), Some(PartState::Led { lit: false }));
    assert_eq!(chip.gpio_level(2), Some(Level::HighZ));
}

#[test]
fn a_reboot_releases_outputs_and_keeps_what_the_board_holds() {
    let mut chip = chip_on(&diagram(
        &[
            r#"["uno:GPIO2","btn1:1.l","",[]]"#,
            r#"["btn1:2.l","uno:GND.1","",[]]"#,
            r#"["uno:GPIO3","led1:A","",[]]"#,
            r#"["led1:C","uno:GND.1","",[]]"#,
        ],
        &[
            r#"{"id":"btn1","type":"litz-pushbutton","attrs":{}}"#,
            r#"{"id":"led1","type":"litz-led","attrs":{}}"#,
        ],
    ));
    chip.press("btn1", true);
    let mut program = vec![sbi(addr::DDRD, 3), sbi(addr::PORTD, 3)];
    program.extend(pulled_up_mirror());
    boot(&mut chip, &program);
    chip.run(100);
    assert!(!pd2(&chip));
    assert_eq!(chip.state("led1"), Some(PartState::Led { lit: true }));

    // The next firmware leaves D3 alone; the button is still held down.
    boot(&mut chip, &pulled_up_mirror());
    chip.run(100);
    assert!(!pd2(&chip), "the button still holds D2 low");
    assert_eq!(chip.state("led1"), Some(PartState::Led { lit: false }));
}

#[test]
fn a_press_raises_a_pin_change_flag_on_a_pulled_up_pin() {
    // PCMSK2 and PCICR watch D2; clear what enabling the pull-up raised,
    // then poll PCIFR.PCIF2 and leave a marker.
    let mut program = vec![sbi(addr::PORTD, 2), ldi(16, 0x04)];
    program.extend_from_slice(&sts(16, addr::PCMSK2));
    program.extend_from_slice(&sts(16, addr::PCICR));
    program.extend_from_slice(&delay(10));
    program.extend_from_slice(&sts(16, addr::PCIFR));
    program.extend_from_slice(&[
        in_from(16, addr::PCIFR - 0x20),
        sbrs(16, 2),
        rjmp(-3),
        ldi(17, 1),
    ]);
    program.extend_from_slice(&sts(17, 0x0100));
    program.push(RJMP_SELF);

    let mut chip = chip_on(&bare_button());
    boot(&mut chip, &program);
    chip.run(500);
    assert_eq!(word_at(&chip, 0), 0, "nothing changed yet");
    chip.press("btn1", true);
    chip.run(500);
    assert_eq!(word_at(&chip, 0), 1);
}

fn servo_on_d9() -> String {
    diagram(
        &[
            r#"["uno:GPIO9","servo1:PWM","",[]]"#,
            r#"["servo1:V+","uno:3V3","",[]]"#,
            r#"["servo1:GND","uno:GND.1","",[]]"#,
        ],
        &[r#"{"id":"servo1","type":"litz-servo","attrs":{}}"#],
    )
}

/// One `us`-microsecond pulse on D9 (PB1) at 16 MHz.
fn pulse_on_d9(us: u16) -> Vec<u16> {
    let mut program = vec![sbi(addr::DDRB, 1), sbi(addr::PORTB, 1)];
    program.extend_from_slice(&delay(us * 4));
    program.extend_from_slice(&[cbi(addr::PORTB, 1), RJMP_SELF]);
    program
}

#[test]
fn a_pulse_shorter_than_the_run_slice_keeps_its_width() {
    for (us, degrees) in [(1_000, 45), (1_500, 90), (2_000, 135)] {
        let mut chip = chip_on(&servo_on_d9());
        boot(&mut chip, &pulse_on_d9(us));
        // Ten milliseconds in one call, far longer than the pulse.
        chip.run(160_000);
        assert_eq!(
            chip.state("servo1"),
            Some(PartState::Servo { degrees }),
            "{us} us"
        );
    }
}

#[test]
fn identical_runs_give_identical_waveforms() {
    let trace = || {
        let mut chip = chip_on(&servo_on_d9());
        chip.start_trace();
        boot(&mut chip, &pulse_on_d9(1_500));
        for _ in 0..10 {
            chip.run(16_000);
        }
        (chip.vcd(), chip.state("servo1"))
    };
    assert_eq!(trace(), trace());
}
