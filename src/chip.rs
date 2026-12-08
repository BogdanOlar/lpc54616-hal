//! Peripheral singletons and interrupts of the LPC54616, for the package the chip feature selects.
//!
//! Written by hand from the PAC (`lpc54616_pac::Interrupt`, the peripheral constants) and the data sheet's pin table.
//! The cfgs `pins_180`, `pins_208` and `flexcomm9` come from `build.rs`.
//! This must stay the last module in `lib.rs` once drivers add `impl_*!` macros that it invokes.

// `interrupt_mod!` documents the `Binding` unsafe trait without a `# Safety` heading.
#![allow(clippy::missing_safety_doc)]

embassy_hal_internal::peripherals! {
    // GPIO pins of the chip's package (data sheet table 4): the 100-pin packages have ports 0 and 1 (64 pins), the
    // TFBGA180 adds ports 2 and 3 and PIO4_0..16 (`pins_180`), the LQFP208 also PIO4_17..31 and PIO5_0..10
    // (`pins_208`). Every pin of a port range is bonded out.
    // PIO0_11/PIO0_12 are SWCLK/SWDIO: only with `swd-pins-as-gpio`.
    PIO0_0, PIO0_1, PIO0_2, PIO0_3, PIO0_4, PIO0_5, PIO0_6, PIO0_7,
    PIO0_8, PIO0_9, PIO0_10,
    #[cfg(feature = "swd-pins-as-gpio")] PIO0_11,
    #[cfg(feature = "swd-pins-as-gpio")] PIO0_12,
    PIO0_13, PIO0_14, PIO0_15, PIO0_16, PIO0_17, PIO0_18, PIO0_19, PIO0_20,
    PIO0_21, PIO0_22, PIO0_23, PIO0_24, PIO0_25, PIO0_26, PIO0_27, PIO0_28,
    PIO0_29, PIO0_30, PIO0_31,
    PIO1_0, PIO1_1, PIO1_2, PIO1_3, PIO1_4, PIO1_5, PIO1_6, PIO1_7,
    PIO1_8, PIO1_9, PIO1_10, PIO1_11, PIO1_12, PIO1_13, PIO1_14, PIO1_15,
    PIO1_16, PIO1_17, PIO1_18, PIO1_19, PIO1_20, PIO1_21, PIO1_22, PIO1_23,
    PIO1_24, PIO1_25, PIO1_26, PIO1_27, PIO1_28, PIO1_29, PIO1_30, PIO1_31,
    #[cfg(pins_180)] PIO2_0, #[cfg(pins_180)] PIO2_1, #[cfg(pins_180)] PIO2_2, #[cfg(pins_180)] PIO2_3,
    #[cfg(pins_180)] PIO2_4, #[cfg(pins_180)] PIO2_5, #[cfg(pins_180)] PIO2_6, #[cfg(pins_180)] PIO2_7,
    #[cfg(pins_180)] PIO2_8, #[cfg(pins_180)] PIO2_9, #[cfg(pins_180)] PIO2_10, #[cfg(pins_180)] PIO2_11,
    #[cfg(pins_180)] PIO2_12, #[cfg(pins_180)] PIO2_13, #[cfg(pins_180)] PIO2_14, #[cfg(pins_180)] PIO2_15,
    #[cfg(pins_180)] PIO2_16, #[cfg(pins_180)] PIO2_17, #[cfg(pins_180)] PIO2_18, #[cfg(pins_180)] PIO2_19,
    #[cfg(pins_180)] PIO2_20, #[cfg(pins_180)] PIO2_21, #[cfg(pins_180)] PIO2_22, #[cfg(pins_180)] PIO2_23,
    #[cfg(pins_180)] PIO2_24, #[cfg(pins_180)] PIO2_25, #[cfg(pins_180)] PIO2_26, #[cfg(pins_180)] PIO2_27,
    #[cfg(pins_180)] PIO2_28, #[cfg(pins_180)] PIO2_29, #[cfg(pins_180)] PIO2_30, #[cfg(pins_180)] PIO2_31,
    #[cfg(pins_180)] PIO3_0, #[cfg(pins_180)] PIO3_1, #[cfg(pins_180)] PIO3_2, #[cfg(pins_180)] PIO3_3,
    #[cfg(pins_180)] PIO3_4, #[cfg(pins_180)] PIO3_5, #[cfg(pins_180)] PIO3_6, #[cfg(pins_180)] PIO3_7,
    #[cfg(pins_180)] PIO3_8, #[cfg(pins_180)] PIO3_9, #[cfg(pins_180)] PIO3_10, #[cfg(pins_180)] PIO3_11,
    #[cfg(pins_180)] PIO3_12, #[cfg(pins_180)] PIO3_13, #[cfg(pins_180)] PIO3_14, #[cfg(pins_180)] PIO3_15,
    #[cfg(pins_180)] PIO3_16, #[cfg(pins_180)] PIO3_17, #[cfg(pins_180)] PIO3_18, #[cfg(pins_180)] PIO3_19,
    #[cfg(pins_180)] PIO3_20, #[cfg(pins_180)] PIO3_21, #[cfg(pins_180)] PIO3_22, #[cfg(pins_180)] PIO3_23,
    #[cfg(pins_180)] PIO3_24, #[cfg(pins_180)] PIO3_25, #[cfg(pins_180)] PIO3_26, #[cfg(pins_180)] PIO3_27,
    #[cfg(pins_180)] PIO3_28, #[cfg(pins_180)] PIO3_29, #[cfg(pins_180)] PIO3_30, #[cfg(pins_180)] PIO3_31,
    #[cfg(pins_180)] PIO4_0, #[cfg(pins_180)] PIO4_1, #[cfg(pins_180)] PIO4_2, #[cfg(pins_180)] PIO4_3,
    #[cfg(pins_180)] PIO4_4, #[cfg(pins_180)] PIO4_5, #[cfg(pins_180)] PIO4_6, #[cfg(pins_180)] PIO4_7,
    #[cfg(pins_180)] PIO4_8, #[cfg(pins_180)] PIO4_9, #[cfg(pins_180)] PIO4_10, #[cfg(pins_180)] PIO4_11,
    #[cfg(pins_180)] PIO4_12, #[cfg(pins_180)] PIO4_13, #[cfg(pins_180)] PIO4_14, #[cfg(pins_180)] PIO4_15,
    #[cfg(pins_180)] PIO4_16,
    #[cfg(pins_208)] PIO4_17, #[cfg(pins_208)] PIO4_18, #[cfg(pins_208)] PIO4_19, #[cfg(pins_208)] PIO4_20,
    #[cfg(pins_208)] PIO4_21, #[cfg(pins_208)] PIO4_22, #[cfg(pins_208)] PIO4_23, #[cfg(pins_208)] PIO4_24,
    #[cfg(pins_208)] PIO4_25, #[cfg(pins_208)] PIO4_26, #[cfg(pins_208)] PIO4_27, #[cfg(pins_208)] PIO4_28,
    #[cfg(pins_208)] PIO4_29, #[cfg(pins_208)] PIO4_30, #[cfg(pins_208)] PIO4_31, #[cfg(pins_208)] PIO5_0,
    #[cfg(pins_208)] PIO5_1, #[cfg(pins_208)] PIO5_2, #[cfg(pins_208)] PIO5_3, #[cfg(pins_208)] PIO5_4,
    #[cfg(pins_208)] PIO5_5, #[cfg(pins_208)] PIO5_6, #[cfg(pins_208)] PIO5_7, #[cfg(pins_208)] PIO5_8,
    #[cfg(pins_208)] PIO5_9, #[cfg(pins_208)] PIO5_10,

    // Pin interrupt slots (PINT, 8) and group interrupts.
    PINT0, PINT1, PINT2, PINT3, PINT4, PINT5, PINT6, PINT7,
    GINT0, GINT1,

    // DMA0 channels (30).
    DMA0_CH0, DMA0_CH1, DMA0_CH2, DMA0_CH3, DMA0_CH4, DMA0_CH5, DMA0_CH6, DMA0_CH7,
    DMA0_CH8, DMA0_CH9, DMA0_CH10, DMA0_CH11, DMA0_CH12, DMA0_CH13, DMA0_CH14, DMA0_CH15,
    DMA0_CH16, DMA0_CH17, DMA0_CH18, DMA0_CH19, DMA0_CH20, DMA0_CH21, DMA0_CH22, DMA0_CH23,
    DMA0_CH24, DMA0_CH25, DMA0_CH26, DMA0_CH27, DMA0_CH28, DMA0_CH29,

    // Flexcomm: one singleton per interface, which every function's driver (USART, SPI, I2C, I2S) takes, as in
    // embassy-imxrt: a Flexcomm can only do one function at a time (PSELID), so the types make that exclusive.
    // The 100-pin packages have 9 (data sheet table 2): Flexcomm 9's signals are all on ports 2..4, which they don't
    // bond out, so FLEXCOMM9 exists only with `flexcomm9` (the 180- and 208-pin packages).
    FLEXCOMM0, FLEXCOMM1, FLEXCOMM2, FLEXCOMM3, FLEXCOMM4,
    FLEXCOMM5, FLEXCOMM6, FLEXCOMM7, FLEXCOMM8,
    #[cfg(flexcomm9)] FLEXCOMM9,

    // Timers.
    // The time driver's timer is the HAL's, not the application's.
    #[cfg(not(feature = "time-driver-ctimer0"))] CTIMER0,
    #[cfg(not(feature = "time-driver-ctimer1"))] CTIMER1,
    #[cfg(not(feature = "time-driver-ctimer2"))] CTIMER2,
    #[cfg(not(feature = "time-driver-ctimer3"))] CTIMER3,
    #[cfg(not(feature = "time-driver-ctimer4"))] CTIMER4,
    MRT0, RIT, UTICK0, SCT0, RTC, WWDT,

    // CAN FD (M_CAN).
    CAN0, CAN1,

    // USB: USB0 = full-speed device (PAC `USB0`), USB1 = high-speed device (PAC `USBHSD`); the host controllers.
    USB0, USB1, USBFSH, USBHSH,

    // Everything else.
    ADC0, CRC, DMIC0, EEPROM, EMC, ENET, FMC, OTPC, SDIF, SMARTCARD0, SMARTCARD1, SPIFI0,
}

embassy_hal_internal::interrupt_mod!(
    WDT_BOD,
    DMA0,
    GINT0,
    GINT1,
    PIN_INT0,
    PIN_INT1,
    PIN_INT2,
    PIN_INT3,
    UTICK0,
    MRT0,
    CTIMER0,
    CTIMER1,
    SCT0,
    CTIMER3,
    FLEXCOMM0,
    FLEXCOMM1,
    FLEXCOMM2,
    FLEXCOMM3,
    FLEXCOMM4,
    FLEXCOMM5,
    FLEXCOMM6,
    FLEXCOMM7,
    ADC0_SEQA,
    ADC0_SEQB,
    ADC0_THCMP,
    DMIC0,
    HWVAD0,
    USB0_NEEDCLK,
    USB0,
    RTC,
    PIN_INT4,
    PIN_INT5,
    PIN_INT6,
    PIN_INT7,
    CTIMER2,
    CTIMER4,
    RIT,
    SPIFI0,
    FLEXCOMM8,
    FLEXCOMM9,
    SDIO,
    CAN0_IRQ0,
    CAN0_IRQ1,
    CAN1_IRQ0,
    CAN1_IRQ1,
    USB1,
    USB1_NEEDCLK,
    ETHERNET,
    ETHERNET_PMT,
    ETHERNET_MACLP,
    EEPROM,
    SMARTCARD0,
    SMARTCARD1,
);

// USB device (`usb.rs`): USB1 = high-speed device (PAC `USBHSD`), sharing its port with the host controller.
#[cfg(feature = "embassy")]
impl_usb!(USB1, USBHSD, USBHSH, USB1);

// CAN (`can.rs`).
impl_can!(CAN0, 0, CAN0_IRQ0, CAN0_IRQ1);
impl_can!(CAN1, 1, CAN1_IRQ0, CAN1_IRQ1);

// CAN pins and their IOCON functions (UM10912 tables 256 to 258).
impl_can_pin!(PIO0_4, CAN0, Rx, Alt1);
impl_can_pin!(PIO0_5, CAN0, Tx, Alt1);
impl_can_pin!(PIO1_2, CAN0, Tx, Alt1);
impl_can_pin!(PIO1_3, CAN0, Rx, Alt1);
#[cfg(pins_180)]
impl_can_pin!(PIO3_18, CAN0, Tx, Alt4);
#[cfg(pins_180)]
impl_can_pin!(PIO3_19, CAN0, Rx, Alt4);
impl_can_pin!(PIO0_0, CAN1, Rx, Alt1);
impl_can_pin!(PIO0_1, CAN1, Tx, Alt1);
impl_can_pin!(PIO1_17, CAN1, Tx, Alt5);
impl_can_pin!(PIO1_18, CAN1, Rx, Alt5);
#[cfg(pins_208)]
impl_can_pin!(PIO4_17, CAN1, Tx, Alt2);
#[cfg(pins_208)]
impl_can_pin!(PIO4_18, CAN1, Rx, Alt2);

// SCT0 outputs and their IOCON functions (`pwm.rs`; UM10912 tables 256 and 258).
impl_sct_output_pin!(PIO0_2, 0, Alt3);
impl_sct_output_pin!(PIO0_3, 1, Alt3);
impl_sct_output_pin!(PIO0_15, 2, Alt4);
impl_sct_output_pin!(PIO0_17, 0, Alt4);
impl_sct_output_pin!(PIO0_18, 1, Alt4);
impl_sct_output_pin!(PIO0_19, 2, Alt4);
impl_sct_output_pin!(PIO0_22, 3, Alt4);
impl_sct_output_pin!(PIO0_23, 4, Alt4);
impl_sct_output_pin!(PIO0_26, 5, Alt4);
impl_sct_output_pin!(PIO0_27, 6, Alt4);
impl_sct_output_pin!(PIO0_28, 7, Alt4);
impl_sct_output_pin!(PIO0_29, 8, Alt4);
impl_sct_output_pin!(PIO0_30, 9, Alt4);
impl_sct_output_pin!(PIO0_31, 3, Alt4);
impl_sct_output_pin!(PIO1_3, 4, Alt4);
impl_sct_output_pin!(PIO1_4, 0, Alt4);
impl_sct_output_pin!(PIO1_8, 1, Alt4);
impl_sct_output_pin!(PIO1_9, 2, Alt4);
impl_sct_output_pin!(PIO1_10, 3, Alt4);
impl_sct_output_pin!(PIO1_17, 4, Alt4);
impl_sct_output_pin!(PIO1_18, 5, Alt4);
impl_sct_output_pin!(PIO1_19, 7, Alt2);
impl_sct_output_pin!(PIO1_23, 0, Alt2);
impl_sct_output_pin!(PIO1_24, 1, Alt2);
impl_sct_output_pin!(PIO1_25, 2, Alt2);
impl_sct_output_pin!(PIO1_26, 3, Alt2);
impl_sct_output_pin!(PIO1_31, 6, Alt4);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO2_2, 6, Alt3);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO2_22, 7, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO2_23, 8, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO2_24, 9, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_10, 3, Alt1);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_12, 8, Alt1);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_13, 9, Alt1);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_14, 4, Alt1);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_18, 5, Alt5);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_19, 6, Alt5);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_20, 7, Alt5);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_26, 0, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_27, 1, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_28, 2, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_29, 3, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_30, 4, Alt2);
#[cfg(pins_180)]
impl_sct_output_pin!(PIO3_31, 5, Alt2);
#[cfg(pins_208)]
impl_sct_output_pin!(PIO5_6, 5, Alt4);
#[cfg(pins_208)]
impl_sct_output_pin!(PIO5_7, 6, Alt4);
#[cfg(pins_208)]
impl_sct_output_pin!(PIO5_8, 7, Alt4);
#[cfg(pins_208)]
impl_sct_output_pin!(PIO5_9, 8, Alt4);
#[cfg(pins_208)]
impl_sct_output_pin!(PIO5_10, 9, Alt4);

// GPIO pins (`gpio.rs`).
impl_pin!(PIO0_0, 0, 0);
impl_pin!(PIO0_1, 0, 1);
impl_pin!(PIO0_2, 0, 2);
impl_pin!(PIO0_3, 0, 3);
impl_pin!(PIO0_4, 0, 4);
impl_pin!(PIO0_5, 0, 5);
impl_pin!(PIO0_6, 0, 6);
impl_pin!(PIO0_7, 0, 7);
impl_pin!(PIO0_8, 0, 8);
impl_pin!(PIO0_9, 0, 9);
impl_pin!(PIO0_10, 0, 10);
#[cfg(feature = "swd-pins-as-gpio")]
impl_pin!(PIO0_11, 0, 11);
#[cfg(feature = "swd-pins-as-gpio")]
impl_pin!(PIO0_12, 0, 12);
impl_pin!(PIO0_13, 0, 13);
impl_pin!(PIO0_14, 0, 14);
impl_pin!(PIO0_15, 0, 15);
impl_pin!(PIO0_16, 0, 16);
impl_pin!(PIO0_17, 0, 17);
impl_pin!(PIO0_18, 0, 18);
impl_pin!(PIO0_19, 0, 19);
impl_pin!(PIO0_20, 0, 20);
impl_pin!(PIO0_21, 0, 21);
impl_pin!(PIO0_22, 0, 22);
impl_pin!(PIO0_23, 0, 23);
impl_pin!(PIO0_24, 0, 24);
impl_pin!(PIO0_25, 0, 25);
impl_pin!(PIO0_26, 0, 26);
impl_pin!(PIO0_27, 0, 27);
impl_pin!(PIO0_28, 0, 28);
impl_pin!(PIO0_29, 0, 29);
impl_pin!(PIO0_30, 0, 30);
impl_pin!(PIO0_31, 0, 31);
impl_pin!(PIO1_0, 1, 0);
impl_pin!(PIO1_1, 1, 1);
impl_pin!(PIO1_2, 1, 2);
impl_pin!(PIO1_3, 1, 3);
impl_pin!(PIO1_4, 1, 4);
impl_pin!(PIO1_5, 1, 5);
impl_pin!(PIO1_6, 1, 6);
impl_pin!(PIO1_7, 1, 7);
impl_pin!(PIO1_8, 1, 8);
impl_pin!(PIO1_9, 1, 9);
impl_pin!(PIO1_10, 1, 10);
impl_pin!(PIO1_11, 1, 11);
impl_pin!(PIO1_12, 1, 12);
impl_pin!(PIO1_13, 1, 13);
impl_pin!(PIO1_14, 1, 14);
impl_pin!(PIO1_15, 1, 15);
impl_pin!(PIO1_16, 1, 16);
impl_pin!(PIO1_17, 1, 17);
impl_pin!(PIO1_18, 1, 18);
impl_pin!(PIO1_19, 1, 19);
impl_pin!(PIO1_20, 1, 20);
impl_pin!(PIO1_21, 1, 21);
impl_pin!(PIO1_22, 1, 22);
impl_pin!(PIO1_23, 1, 23);
impl_pin!(PIO1_24, 1, 24);
impl_pin!(PIO1_25, 1, 25);
impl_pin!(PIO1_26, 1, 26);
impl_pin!(PIO1_27, 1, 27);
impl_pin!(PIO1_28, 1, 28);
impl_pin!(PIO1_29, 1, 29);
impl_pin!(PIO1_30, 1, 30);
impl_pin!(PIO1_31, 1, 31);
#[cfg(pins_180)]
impl_pin!(PIO2_0, 2, 0);
#[cfg(pins_180)]
impl_pin!(PIO2_1, 2, 1);
#[cfg(pins_180)]
impl_pin!(PIO2_2, 2, 2);
#[cfg(pins_180)]
impl_pin!(PIO2_3, 2, 3);
#[cfg(pins_180)]
impl_pin!(PIO2_4, 2, 4);
#[cfg(pins_180)]
impl_pin!(PIO2_5, 2, 5);
#[cfg(pins_180)]
impl_pin!(PIO2_6, 2, 6);
#[cfg(pins_180)]
impl_pin!(PIO2_7, 2, 7);
#[cfg(pins_180)]
impl_pin!(PIO2_8, 2, 8);
#[cfg(pins_180)]
impl_pin!(PIO2_9, 2, 9);
#[cfg(pins_180)]
impl_pin!(PIO2_10, 2, 10);
#[cfg(pins_180)]
impl_pin!(PIO2_11, 2, 11);
#[cfg(pins_180)]
impl_pin!(PIO2_12, 2, 12);
#[cfg(pins_180)]
impl_pin!(PIO2_13, 2, 13);
#[cfg(pins_180)]
impl_pin!(PIO2_14, 2, 14);
#[cfg(pins_180)]
impl_pin!(PIO2_15, 2, 15);
#[cfg(pins_180)]
impl_pin!(PIO2_16, 2, 16);
#[cfg(pins_180)]
impl_pin!(PIO2_17, 2, 17);
#[cfg(pins_180)]
impl_pin!(PIO2_18, 2, 18);
#[cfg(pins_180)]
impl_pin!(PIO2_19, 2, 19);
#[cfg(pins_180)]
impl_pin!(PIO2_20, 2, 20);
#[cfg(pins_180)]
impl_pin!(PIO2_21, 2, 21);
#[cfg(pins_180)]
impl_pin!(PIO2_22, 2, 22);
#[cfg(pins_180)]
impl_pin!(PIO2_23, 2, 23);
#[cfg(pins_180)]
impl_pin!(PIO2_24, 2, 24);
#[cfg(pins_180)]
impl_pin!(PIO2_25, 2, 25);
#[cfg(pins_180)]
impl_pin!(PIO2_26, 2, 26);
#[cfg(pins_180)]
impl_pin!(PIO2_27, 2, 27);
#[cfg(pins_180)]
impl_pin!(PIO2_28, 2, 28);
#[cfg(pins_180)]
impl_pin!(PIO2_29, 2, 29);
#[cfg(pins_180)]
impl_pin!(PIO2_30, 2, 30);
#[cfg(pins_180)]
impl_pin!(PIO2_31, 2, 31);
#[cfg(pins_180)]
impl_pin!(PIO3_0, 3, 0);
#[cfg(pins_180)]
impl_pin!(PIO3_1, 3, 1);
#[cfg(pins_180)]
impl_pin!(PIO3_2, 3, 2);
#[cfg(pins_180)]
impl_pin!(PIO3_3, 3, 3);
#[cfg(pins_180)]
impl_pin!(PIO3_4, 3, 4);
#[cfg(pins_180)]
impl_pin!(PIO3_5, 3, 5);
#[cfg(pins_180)]
impl_pin!(PIO3_6, 3, 6);
#[cfg(pins_180)]
impl_pin!(PIO3_7, 3, 7);
#[cfg(pins_180)]
impl_pin!(PIO3_8, 3, 8);
#[cfg(pins_180)]
impl_pin!(PIO3_9, 3, 9);
#[cfg(pins_180)]
impl_pin!(PIO3_10, 3, 10);
#[cfg(pins_180)]
impl_pin!(PIO3_11, 3, 11);
#[cfg(pins_180)]
impl_pin!(PIO3_12, 3, 12);
#[cfg(pins_180)]
impl_pin!(PIO3_13, 3, 13);
#[cfg(pins_180)]
impl_pin!(PIO3_14, 3, 14);
#[cfg(pins_180)]
impl_pin!(PIO3_15, 3, 15);
#[cfg(pins_180)]
impl_pin!(PIO3_16, 3, 16);
#[cfg(pins_180)]
impl_pin!(PIO3_17, 3, 17);
#[cfg(pins_180)]
impl_pin!(PIO3_18, 3, 18);
#[cfg(pins_180)]
impl_pin!(PIO3_19, 3, 19);
#[cfg(pins_180)]
impl_pin!(PIO3_20, 3, 20);
#[cfg(pins_180)]
impl_pin!(PIO3_21, 3, 21);
#[cfg(pins_180)]
impl_pin!(PIO3_22, 3, 22);
#[cfg(pins_180)]
impl_pin!(PIO3_23, 3, 23);
#[cfg(pins_180)]
impl_pin!(PIO3_24, 3, 24);
#[cfg(pins_180)]
impl_pin!(PIO3_25, 3, 25);
#[cfg(pins_180)]
impl_pin!(PIO3_26, 3, 26);
#[cfg(pins_180)]
impl_pin!(PIO3_27, 3, 27);
#[cfg(pins_180)]
impl_pin!(PIO3_28, 3, 28);
#[cfg(pins_180)]
impl_pin!(PIO3_29, 3, 29);
#[cfg(pins_180)]
impl_pin!(PIO3_30, 3, 30);
#[cfg(pins_180)]
impl_pin!(PIO3_31, 3, 31);
#[cfg(pins_180)]
impl_pin!(PIO4_0, 4, 0);
#[cfg(pins_180)]
impl_pin!(PIO4_1, 4, 1);
#[cfg(pins_180)]
impl_pin!(PIO4_2, 4, 2);
#[cfg(pins_180)]
impl_pin!(PIO4_3, 4, 3);
#[cfg(pins_180)]
impl_pin!(PIO4_4, 4, 4);
#[cfg(pins_180)]
impl_pin!(PIO4_5, 4, 5);
#[cfg(pins_180)]
impl_pin!(PIO4_6, 4, 6);
#[cfg(pins_180)]
impl_pin!(PIO4_7, 4, 7);
#[cfg(pins_180)]
impl_pin!(PIO4_8, 4, 8);
#[cfg(pins_180)]
impl_pin!(PIO4_9, 4, 9);
#[cfg(pins_180)]
impl_pin!(PIO4_10, 4, 10);
#[cfg(pins_180)]
impl_pin!(PIO4_11, 4, 11);
#[cfg(pins_180)]
impl_pin!(PIO4_12, 4, 12);
#[cfg(pins_180)]
impl_pin!(PIO4_13, 4, 13);
#[cfg(pins_180)]
impl_pin!(PIO4_14, 4, 14);
#[cfg(pins_180)]
impl_pin!(PIO4_15, 4, 15);
#[cfg(pins_180)]
impl_pin!(PIO4_16, 4, 16);
#[cfg(pins_208)]
impl_pin!(PIO4_17, 4, 17);
#[cfg(pins_208)]
impl_pin!(PIO4_18, 4, 18);
#[cfg(pins_208)]
impl_pin!(PIO4_19, 4, 19);
#[cfg(pins_208)]
impl_pin!(PIO4_20, 4, 20);
#[cfg(pins_208)]
impl_pin!(PIO4_21, 4, 21);
#[cfg(pins_208)]
impl_pin!(PIO4_22, 4, 22);
#[cfg(pins_208)]
impl_pin!(PIO4_23, 4, 23);
#[cfg(pins_208)]
impl_pin!(PIO4_24, 4, 24);
#[cfg(pins_208)]
impl_pin!(PIO4_25, 4, 25);
#[cfg(pins_208)]
impl_pin!(PIO4_26, 4, 26);
#[cfg(pins_208)]
impl_pin!(PIO4_27, 4, 27);
#[cfg(pins_208)]
impl_pin!(PIO4_28, 4, 28);
#[cfg(pins_208)]
impl_pin!(PIO4_29, 4, 29);
#[cfg(pins_208)]
impl_pin!(PIO4_30, 4, 30);
#[cfg(pins_208)]
impl_pin!(PIO4_31, 4, 31);
#[cfg(pins_208)]
impl_pin!(PIO5_0, 5, 0);
#[cfg(pins_208)]
impl_pin!(PIO5_1, 5, 1);
#[cfg(pins_208)]
impl_pin!(PIO5_2, 5, 2);
#[cfg(pins_208)]
impl_pin!(PIO5_3, 5, 3);
#[cfg(pins_208)]
impl_pin!(PIO5_4, 5, 4);
#[cfg(pins_208)]
impl_pin!(PIO5_5, 5, 5);
#[cfg(pins_208)]
impl_pin!(PIO5_6, 5, 6);
#[cfg(pins_208)]
impl_pin!(PIO5_7, 5, 7);
#[cfg(pins_208)]
impl_pin!(PIO5_8, 5, 8);
#[cfg(pins_208)]
impl_pin!(PIO5_9, 5, 9);
#[cfg(pins_208)]
impl_pin!(PIO5_10, 5, 10);
