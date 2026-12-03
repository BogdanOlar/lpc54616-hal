//! Peripheral singletons and interrupts of the LPC54616J512BD100 (LQFP100).
//!
//! Written by hand from the PAC (`lpc54616_pac::Interrupt`, the peripheral constants) and the data sheet's pin table.
//! This must stay the last module in `lib.rs` once drivers add `impl_*!` macros that it invokes.

// `interrupt_mod!` documents the `Binding` unsafe trait without a `# Safety` heading.
#![allow(clippy::missing_safety_doc)]

embassy_hal_internal::peripherals! {
    // GPIO: ports 0 and 1 are all the LQFP100 has (data sheet table 4), and all 64 pins are bonded out.
    // PIO0_11/PIO0_12 are SWCLK/SWDIO.
    PIO0_0, PIO0_1, PIO0_2, PIO0_3, PIO0_4, PIO0_5, PIO0_6, PIO0_7,
    PIO0_8, PIO0_9, PIO0_10, PIO0_11, PIO0_12, PIO0_13, PIO0_14, PIO0_15,
    PIO0_16, PIO0_17, PIO0_18, PIO0_19, PIO0_20, PIO0_21, PIO0_22, PIO0_23,
    PIO0_24, PIO0_25, PIO0_26, PIO0_27, PIO0_28, PIO0_29, PIO0_30, PIO0_31,
    PIO1_0, PIO1_1, PIO1_2, PIO1_3, PIO1_4, PIO1_5, PIO1_6, PIO1_7,
    PIO1_8, PIO1_9, PIO1_10, PIO1_11, PIO1_12, PIO1_13, PIO1_14, PIO1_15,
    PIO1_16, PIO1_17, PIO1_18, PIO1_19, PIO1_20, PIO1_21, PIO1_22, PIO1_23,
    PIO1_24, PIO1_25, PIO1_26, PIO1_27, PIO1_28, PIO1_29, PIO1_30, PIO1_31,

    // Pin interrupt slots (PINT, 8) and group interrupts.
    PINT0, PINT1, PINT2, PINT3, PINT4, PINT5, PINT6, PINT7,
    GINT0, GINT1,

    // DMA0 channels (30).
    DMA0_CH0, DMA0_CH1, DMA0_CH2, DMA0_CH3, DMA0_CH4, DMA0_CH5, DMA0_CH6, DMA0_CH7,
    DMA0_CH8, DMA0_CH9, DMA0_CH10, DMA0_CH11, DMA0_CH12, DMA0_CH13, DMA0_CH14, DMA0_CH15,
    DMA0_CH16, DMA0_CH17, DMA0_CH18, DMA0_CH19, DMA0_CH20, DMA0_CH21, DMA0_CH22, DMA0_CH23,
    DMA0_CH24, DMA0_CH25, DMA0_CH26, DMA0_CH27, DMA0_CH28, DMA0_CH29,

    // Flexcomm: one singleton per interface, whichever function (USART/SPI/I2C/I2S) a driver gives it.
    FLEXCOMM0, FLEXCOMM1, FLEXCOMM2, FLEXCOMM3, FLEXCOMM4,
    FLEXCOMM5, FLEXCOMM6, FLEXCOMM7, FLEXCOMM8, FLEXCOMM9,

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
