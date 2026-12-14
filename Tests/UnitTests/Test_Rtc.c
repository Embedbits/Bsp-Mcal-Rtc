/**
 * \author Mr.Nobody
 * \file Test_Rtc.c
 * \ingroup Rtc
 * \brief Unit tests of the Rtc module (STM32C0).
 *
 * Rtc.c and Rtc_Reg.c are compiled unchanged. RTC registers are emulated by RegMem (plain
 * memory: write-1-to-clear and other hardware side effects are not emulated). The INIT/INITF,
 * the BYPSHAD/RSF and the ALRAE -> ALRAWF handshakes are emulated by a small RegMem HW
 * model (\ref UtRtc_HwModel), activated per test right before the call under test, the same
 * pattern as the Wwdg module tests. Rcc, Pwr, Nvic, Exti and Gpio are mocked by CMock, the
 * handler the module registers at the Nvic is captured by a stub so that the tests can run the
 * interrupt handler.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Rtc_Port.h"                        /* Module under test              */
#include "MockRcc_Port.h"                    /* RCC module mock                */
#include "MockPwr_Port.h"                    /* PWR module mock                */
#include "MockNvic_Port.h"                   /* NVIC module mock               */
#include "MockExti_Port.h"                   /* EXTI module mock               */
#include "MockGpio_Port.h"                   /* GPIO module mock               */
#include "Stm32.h"                           /* RTC registers definition       */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void                UtRtc_HwModel( void );
static void                UtRtc_HwModel_NoSync( void );
static void                UtRtc_FillDefaultConfig( rtc_Config_t * const config );
static void                UtRtc_InitAdopt( void );
static void                UtRtc_ExpectClockRunning( rcc_Rtc_ClkSource_t clkSource,
                                                     rcc_PeriphId_t      periphId );
static void                UtRtc_ExpectIrqSetup( uint32_t irqPriority );
static void                UtRtc_AlarmCallback( void );
static nvic_RequestState_t UtRtc_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                      const nvic_IsrCallback_t irqHandler,
                                                      int callCnt );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Default interrupt priority used by the tests (any valid value works) */
#define UT_RTC_IRQ_PRIO                      ( 2u )

/** Year of the known valid date used by most calendar tests (2026-10-21, a Wednesday) */
#define UT_RTC_YEAR                          ( 2026u )
#define UT_RTC_MONTH                         ( 10u )
#define UT_RTC_DAY                           ( 21u )
#define UT_RTC_HOUR                          ( 12u )
#define UT_RTC_MINUTE                        ( 34u )
#define UT_RTC_SECOND                        ( 56u )

/** 2024-02-29 (leap day, a Thursday) Unix timestamp used by the Unix time round trip test */
#define UT_RTC_LEAP_UNIX_TIME                ( 1709164800u )
#define UT_RTC_LEAP_YEAR                     ( 2024u )
#define UT_RTC_LEAP_MONTH                    ( 2u )
#define UT_RTC_LEAP_DAY                      ( 29u )

/** 2000-01-06 00:00:00, exactly 10962 days (an exact multiple of 7) after the Unix epoch
 *  1970-01-01: its weekday only depends on 1970-01-01 itself being a Thursday
 *  (RTC_WEEKDAY_EPOCH_OFFSET), locking in that anchor without needing a pre-2000 date (out of
 *  the supported RTC_YEAR_BASE .. RTC_YEAR_MAX range). */
#define UT_RTC_EPOCH_ANCHOR_UNIX_TIME        ( 947116800u )
#define UT_RTC_EPOCH_ANCHOR_YEAR             ( 2000u )
#define UT_RTC_EPOCH_ANCHOR_MONTH            ( 1u )
#define UT_RTC_EPOCH_ANCHOR_DAY              ( 6u )

/** Invalid field values used by the validation tests */
#define UT_RTC_MONTH_INVALID                 ( 13u )
#define UT_RTC_MONTH_ZERO                    ( 0u )
#define UT_RTC_MONTH_APRIL                   ( 4u )
#define UT_RTC_MONTH_FEBRUARY                ( 2u )
#define UT_RTC_DAY_INVALID_APRIL             ( 31u )
#define UT_RTC_DAY_FEB_29                    ( 29u )
#define UT_RTC_YEAR_NOT_LEAP                 ( 2023u )
#define UT_RTC_YEAR_LEAP_400                 ( 2000u )
#define UT_RTC_YEAR_TOO_LOW                  ( 1999u )
#define UT_RTC_YEAR_TOO_HIGH                 ( 2100u )
#define UT_RTC_HOUR_INVALID                  ( 24u )
#define UT_RTC_MINUTE_INVALID                ( 60u )
#define UT_RTC_SECOND_INVALID                ( 60u )
#define UT_RTC_MS_INVALID                    ( 1000u )

/** Alarm configuration used by the alarm tests (day 15, 06:30:45) */
#define UT_RTC_ALARM_DAY                     ( 15u )
#define UT_RTC_ALARM_HOUR                    ( 6u )
#define UT_RTC_ALARM_MINUTE                  ( 30u )
#define UT_RTC_ALARM_SECOND                  ( 45u )
#define UT_RTC_ALARM_DAY_TENS                ( 1u )
#define UT_RTC_ALARM_DAY_ONES                ( 5u )
#define UT_RTC_ALARM_HOUR_TENS               ( 0u )
#define UT_RTC_ALARM_HOUR_ONES               ( 6u )
#define UT_RTC_ALARM_MIN_TENS                ( 3u )
#define UT_RTC_ALARM_MIN_ONES                ( 0u )
#define UT_RTC_ALARM_SEC_TENS                ( 4u )
#define UT_RTC_ALARM_SEC_ONES                ( 5u )

/** BCD digits of the preset timestamp used by \ref Ut_Rtc_Get_Timestamp_PresetRegisters_DecodesFields */
#define UT_RTC_TS_HOUR_TENS                  ( 1u )
#define UT_RTC_TS_HOUR_ONES                  ( 2u )
#define UT_RTC_TS_MIN_TENS                   ( 3u )
#define UT_RTC_TS_MIN_ONES                   ( 4u )
#define UT_RTC_TS_SEC_TENS                   ( 5u )
#define UT_RTC_TS_SEC_ONES                   ( 6u )
#define UT_RTC_TS_DAY_TENS                   ( 2u )
#define UT_RTC_TS_DAY_ONES                   ( 1u )

/** Calibration values used by the calibration tests, in parts per billion */
#define UT_RTC_CALIB_POSITIVE_PPB            ( 400000 )
#define UT_RTC_CALIB_NEGATIVE_PPB            ( -20000 )
#define UT_RTC_CALIB_TOO_NEGATIVE_PPB        ( -600000 )
#define UT_RTC_CALIB_TOO_POSITIVE_PPB        ( 600000 )
#define UT_RTC_CALIB_TOLERANCE_PPB           ( 1000 )
#define UT_RTC_CALM_MAX                      ( 511u )

/** Time shifts used by the time-shift tests, in milliseconds, and the SUBFS they produce */
#define UT_RTC_SHIFT_MS                      ( 500 )
#define UT_RTC_SHIFT_NEGATIVE_MS             ( -250 )
#define UT_RTC_SHIFT_SUBFS_POSITIVE          ( 128u )
#define UT_RTC_SHIFT_SUBFS_NEGATIVE          ( 64u )

/** Prescalers of the LSE / HSE clock sources (PREDIV_A, PREDIV_S) */
#define UT_RTC_PREDIV_A_LSE                  ( 127u )
#define UT_RTC_PREDIV_S_LSE                  ( 255u )
#define UT_RTC_PREDIV_A_HSE                  ( 99u )
#define UT_RTC_PREDIV_S_HSE                  ( 9999u )

/** Sub-second register value and the millisecond it is converted to (PREDIV_S 255) */
#define UT_RTC_SSR_HALF_SECOND               ( 127u )
#define UT_RTC_MS_HALF_SECOND                ( 500u )

/** Default RTC interrupt priority (lowest of the Cortex-M0+ priorities 0 - 3) */
#define UT_RTC_DEFAULT_IRQ_PRIO              ( 3u )

/** Backup register count / index / data pattern used by the backup register tests */
#define UT_RTC_BACKUP_CNT                    ( 4u )
#define UT_RTC_BACKUP_INDEX                  ( 2u )
#define UT_RTC_BACKUP_INDEX_INVALID          ( 4u )
#define UT_RTC_BACKUP_DATA                   ( 0xA5A5u )
#define UT_RTC_BACKUP_DATA_TOO_WIDE          ( 0x10000u )
#define UT_RTC_BACKUP_DATA_READ              ( 0x1234u )

/** Interrupt priority used by \ref Ut_Rtc_Set_IrqPriority_Get_IrqPriority_CachesValue */
#define UT_RTC_IRQ_PRIO_NEW                  ( 1u )

/** Value that is not an item of any enumeration (invalid pin / source) */
#define UT_RTC_INVALID_ITEM                  ( 99u )

/** Pins of the packages with 48 pins and more exist on every line except STM32C011 */
#if defined(STM32C031xx) || \
    defined(STM32C051xx) || \
    defined(STM32C071xx) || \
    defined(STM32C091xx) || \
    defined(STM32C092xx)
#define UT_RTC_PINS_48                       ( 1u )
#endif

/* ========================== LOCAL VARIABLES =============================== */

/** Line configuration the module is expected to pass to the Exti module */
static const exti_LineConfig_t utRtc_LineConfig =
{
    .LineMode    = EXTI_LINE_MODE_INTERRUPT,
    .TriggerEdge = EXTI_TRIGGER_EDGE_NONE
};

/** Handler of the RTC interrupt registered by the module at the Nvic */
static nvic_IsrCallback_t utRtc_Isr = RTC_NULL_PTR;

/** Count of the calls of \ref UtRtc_AlarmCallback */
static uint32_t utRtc_AlarmCallbackCnt = 0u;

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utRtc_Isr              = RTC_NULL_PTR;
    utRtc_AlarmCallbackCnt = 0u;

    Nvic_Set_PeriphIrq_Handler_Stub( UtRtc_NvicSetHandlerStub );
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief The module version is returned with the fields populated.
 * \par Expected results
 * Major / minor / patch fields hold the compiled-in version.
 */
void Ut_Rtc_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    const rtc_ModuleVersion_t version = Rtc_Get_ModuleVersion();

    TEST_ASSERT_EQUAL( 1u, version.Major );
    TEST_ASSERT_EQUAL( 0u, version.Minor );
    TEST_ASSERT_EQUAL( 0u, version.Patch );
}

/* ========================== DEFAULT CONFIG ================================= */

/**
 * \brief A null configuration pointer is rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Get_DefaultConfig_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_DefaultConfig( RTC_NULL_PTR ) );
}


/**
 * \brief A valid configuration pointer is filled with the LSE / 2000-01-01 defaults.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, ClkSrc is LSE, the default date is 2000-01-01 00:00:00, the
 * interrupt priority is the lowest of the 2 priority bits (3).
 */
void Ut_Rtc_Get_DefaultConfig_ValidPtr_FillsDefaults( void )
{
    rtc_Config_t config;

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( RTC_CLK_SRC_LSE, config.ClkSrc );
    TEST_ASSERT_EQUAL( RTC_FUNCTION_INACTIVE, config.ForceInit );
    TEST_ASSERT_EQUAL( RTC_YEAR_BASE, config.DefaultDateTime.Year );
    TEST_ASSERT_EQUAL( 1u, config.DefaultDateTime.Month );
    TEST_ASSERT_EQUAL( 1u, config.DefaultDateTime.Day );
    TEST_ASSERT_EQUAL( UT_RTC_DEFAULT_IRQ_PRIO, config.IrqPriority );
}

/* ============================== INIT ======================================= */

/**
 * \brief A null configuration pointer is rejected, nothing is read or written.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, no mock is called.
 */
void Ut_Rtc_Init_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( RTC_NULL_PTR ) );
}


/**
 * \brief An invalid default date (month 13) is rejected before any register is touched.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, no mock is called.
 */
void Ut_Rtc_Init_InvalidDate_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    config.DefaultDateTime.Month = UT_RTC_MONTH_INVALID;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief An unknown clock source is rejected before any register is touched.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, no mock is called.
 */
void Ut_Rtc_Init_InvalidClockSource_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    config.ClkSrc = (rtc_ClkSource_t)UT_RTC_INVALID_ITEM;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief The requested clock source is already selected and running with an initialized
 *        calendar: the module adopts it (calendar state VALID) without writing TR/DR.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, \ref Rtc_Get_TimeState reports \ref RTC_TIME_VALID, TR/DR
 * stay zero (not written), the APB interface clock and the interrupt are activated.
 */
void Ut_Rtc_Init_RunningCalendarSameSource_AdoptsWithoutWrite( void )
{
    rtc_Config_t     config;
    rtc_TimeState_t  timeState;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_TimeState( &timeState ) );
    TEST_ASSERT_EQUAL( RTC_TIME_VALID, timeState );
    TEST_ASSERT_EQUAL( 0u, RTC->TR );
    TEST_ASSERT_EQUAL( 0u, RTC->DR );
    TEST_ASSERT_NOT_NULL( utRtc_Isr );
}


/**
 * \brief The requested clock source is not enabled yet and the calendar was never
 *        initialized: the module enables the clock and initializes the default date/time and
 *        the LSE prescalers.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, \ref Rtc_Get_TimeState reports \ref RTC_TIME_LOST, the
 * readback date matches the 2000-01-01 00:00:00 default with the correct (Saturday) weekday,
 * PRER holds 127 / 255.
 */
void Ut_Rtc_Init_LostCalendar_InitializesDefaultDateTime( void )
{
    rtc_Config_t     config;
    rtc_TimeState_t  timeState;
    rtc_DateTime_t   dateTime;

    UtRtc_FillDefaultConfig( &config );

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_RtcClkSource_ReturnThruPtr_clkSource( &( rcc_Rtc_ClkSource_t ){ RCC_RTC_CLK_SOURCE_LSE } );
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_INACTIVE } );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTCAPB, RCC_REQUEST_OK );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_TimeState( &timeState ) );
    TEST_ASSERT_EQUAL( RTC_TIME_LOST, timeState );
    TEST_ASSERT_EQUAL( ( ( UT_RTC_PREDIV_A_LSE << RTC_PRER_PREDIV_A_Pos ) |
                         ( UT_RTC_PREDIV_S_LSE << RTC_PRER_PREDIV_S_Pos )    ),
                       RTC->PRER );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_DateTime( &dateTime ) );
    TEST_ASSERT_EQUAL( RTC_YEAR_BASE, dateTime.Year );
    TEST_ASSERT_EQUAL( 1u, dateTime.Month );
    TEST_ASSERT_EQUAL( 1u, dateTime.Day );
    TEST_ASSERT_EQUAL( RTC_WEEKDAY_SATURDAY, dateTime.WeekDay );
    TEST_ASSERT_EQUAL( 0u, dateTime.Hour );
}


/**
 * \brief The HSE divided clock source starts a lost calendar with the 1 MHz prescalers.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, PRER holds 99 / 9999, the periph id of the HSE / 32 source
 * is enabled.
 */
void Ut_Rtc_Init_HseDivSource_UsesMegahertzPrescalers( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    config.ClkSrc = RTC_CLK_SRC_HSE_DIV;

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_ERROR );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_HSE_DIV32, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_INACTIVE } );
    Rcc_Set_RtcClkSource_ExpectAndReturn( RCC_RTC_CLK_SOURCE_HSE_DIV, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTC_HSE_DIV32, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTCAPB, RCC_REQUEST_OK );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( ( ( UT_RTC_PREDIV_A_HSE << RTC_PRER_PREDIV_A_Pos ) |
                         ( UT_RTC_PREDIV_S_HSE << RTC_PRER_PREDIV_S_Pos )    ),
                       RTC->PRER );
}


/**
 * \brief The backup domain has no clock source selected (RTCSEL = no clock after the first
 *        power-up or an RTC domain reset, \ref Rcc_Get_RtcClkSource reports an error): the
 *        module selects and enables the requested source and initializes the calendar.
 * \par Expected results
 * \ref Rcc_Set_RtcClkSource and \ref Rcc_Set_PeriphActive are called with the requested source
 * (the mocks verify it), \ref RTC_REQUEST_OK is returned, \ref Rtc_Get_TimeState reports
 * \ref RTC_TIME_LOST.
 */
void Ut_Rtc_Init_NoSourceSelected_SelectsRequestedSource( void )
{
    rtc_Config_t     config;
    rtc_TimeState_t  timeState;

    UtRtc_FillDefaultConfig( &config );

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_ERROR );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_INACTIVE } );
    Rcc_Set_RtcClkSource_ExpectAndReturn( RCC_RTC_CLK_SOURCE_LSE, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTCAPB, RCC_REQUEST_OK );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_TimeState( &timeState ) );
    TEST_ASSERT_EQUAL( RTC_TIME_LOST, timeState );
}


/**
 * \brief The requested clock source is selected but its clock is not enabled yet, the calendar
 *        runs: the module only enables the clock and adopts the calendar.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, the calendar state is \ref RTC_TIME_VALID.
 */
void Ut_Rtc_Init_SourceSelectedClockOff_EnablesClockAndAdopts( void )
{
    rtc_Config_t    config;
    rtc_TimeState_t timeState;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_RtcClkSource_ReturnThruPtr_clkSource( &( rcc_Rtc_ClkSource_t ){ RCC_RTC_CLK_SOURCE_LSE } );
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_INACTIVE } );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTCAPB, RCC_REQUEST_OK );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_TimeState( &timeState ) );
    TEST_ASSERT_EQUAL( RTC_TIME_VALID, timeState );
}


/**
 * \brief The clock of the requested source can not be enabled.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, the APB interface clock and the interrupt are not touched.
 */
void Ut_Rtc_Init_SourceEnableFails_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_RtcClkSource_ReturnThruPtr_clkSource( &( rcc_Rtc_ClkSource_t ){ RCC_RTC_CLK_SOURCE_LSE } );
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_INACTIVE } );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief The state of the clock can not be read from the Rcc module.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, nothing else is called.
 */
void Ut_Rtc_Init_PeriphStateReadFails_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_ERROR );
    Rcc_Get_PeriphState_IgnoreArg_funcState();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief A different clock source is already selected by the hardware: Rcc is expected to
 *        reject the change (RTCSEL write-once rule), the module stays uninitialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, a later call that requires the module to be initialized
 * also fails.
 */
void Ut_Rtc_Init_DifferentSourceLocked_ReturnsError( void )
{
    rtc_Config_t     config;
    rtc_TimeState_t  timeState;

    UtRtc_FillDefaultConfig( &config );

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_RtcClkSource_ReturnThruPtr_clkSource( &( rcc_Rtc_ClkSource_t ){ RCC_RTC_CLK_SOURCE_LSI } );
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_INACTIVE } );
    Rcc_Set_RtcClkSource_ExpectAndReturn( RCC_RTC_CLK_SOURCE_LSE, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_TimeState( &timeState ) );
}


/**
 * \brief A different clock source is selectable (RTCSEL accepted by Rcc) but its clock can not
 *        be enabled.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Init_NewSourceEnableFails_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_ERROR );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_INACTIVE } );
    Rcc_Set_RtcClkSource_ExpectAndReturn( RCC_RTC_CLK_SOURCE_LSE, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief The APB interface clock of the RTC can not be enabled.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, the module stays uninitialized, the interrupt is not
 * touched.
 */
void Ut_Rtc_Init_ApbClockEnableFails_ReturnsError( void )
{
    rtc_Config_t    config;
    rtc_TimeState_t timeState;

    UtRtc_FillDefaultConfig( &config );

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_RtcClkSource_ReturnThruPtr_clkSource( &( rcc_Rtc_ClkSource_t ){ RCC_RTC_CLK_SOURCE_LSE } );
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_LSE, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_ACTIVE } );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTCAPB, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_TimeState( &timeState ) );
}


/**
 * \brief The initialization mode is not entered (INITF never rises): the lost calendar can not
 *        be initialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, ICSR.INIT is cleared again, the module stays uninitialized.
 */
void Ut_Rtc_Init_InitModeTimeout_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->ICSR & RTC_ICSR_INIT ) );
}


/**
 * \brief The shadow registers do not synchronize after the calendar initialization.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Init_ShadowNotSynchronized_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel_NoSync ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief ForceInit initializes the calendar although an initialized calendar runs with the
 *        requested source.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, the calendar state is \ref RTC_TIME_LOST and the default date
 * is written.
 */
void Ut_Rtc_Init_ForceInit_ReinitializesRunningCalendar( void )
{
    rtc_Config_t    config;
    rtc_TimeState_t timeState;

    UtRtc_FillDefaultConfig( &config );
    config.ForceInit = RTC_FUNCTION_ACTIVE;
    RTC->ICSR = RTC_ICSR_INITS;

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_TimeState( &timeState ) );
    TEST_ASSERT_EQUAL( RTC_TIME_LOST, timeState );
    TEST_ASSERT_NOT_EQUAL( 0u, RTC->DR );
}


/**
 * \brief The Nvic rejects the interrupt priority: the module stays uninitialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, neither the handler nor the EXTI line is touched.
 */
void Ut_Rtc_Init_NvicPriorityFails_ReturnsError( void )
{
    rtc_Config_t    config;
    rtc_TimeState_t timeState;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, UT_RTC_IRQ_PRIO, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_TimeState( &timeState ) );
    TEST_ASSERT_NULL( utRtc_Isr );
}


/**
 * \brief The Nvic can not enable the RTC line: the module stays uninitialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, the EXTI line is not touched.
 */
void Ut_Rtc_Init_NvicActiveFails_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, UT_RTC_IRQ_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief The Exti rejects the line 19: the NVIC line enabled before is disabled again.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, \ref Nvic_Set_PeriphIrq_Inactive is called once.
 */
void Ut_Rtc_Init_ExtiLineFails_DisablesNvicLine( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, UT_RTC_IRQ_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, NVIC_REQUEST_OK );
    Exti_Set_LineActive_ExpectAndReturn( EXTI_LINE_RTC, &utRtc_LineConfig, EXTI_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Init( &config ) );
}


/**
 * \brief A second Init of an initialized module repeats the same sequence and succeeds.
 * \par Expected results
 * Both Init calls return \ref RTC_REQUEST_OK, the module stays initialized.
 */
void Ut_Rtc_Init_CalledTwice_StaysInitialized( void )
{
    rtc_Config_t    config;
    rtc_TimeState_t timeState;

    UtRtc_InitAdopt();
    UtRtc_FillDefaultConfig( &config );

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_TimeState( &timeState ) );
}

/* ============================= DEINIT ====================================== */

/**
 * \brief The Deinit deactivates the EXTI line and the NVIC line of the RTC.
 * \par Expected results
 * \ref Exti_Set_LineInactive and \ref Nvic_Set_PeriphIrq_Inactive are called once, \ref RTC_REQUEST_OK
 * is returned, the module is uninitialized.
 */
void Ut_Rtc_Deinit_AfterInit_DeactivatesInterrupt( void )
{
    rtc_TimeState_t timeState;

    UtRtc_InitAdopt();
    Exti_Set_LineInactive_ExpectAndReturn( EXTI_LINE_RTC, EXTI_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Deinit() );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_TimeState( &timeState ) );
}


/**
 * \brief The Deinit of a module that is not initialized touches nothing.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, no mock is called.
 */
void Ut_Rtc_Deinit_NotInitialized_ReturnsOkWithoutCalls( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Deinit() );
}


/**
 * \brief The Exti or the Nvic refuses the deactivation.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned (both modules are always tried), the module is
 * deinitialized anyway.
 */
void Ut_Rtc_Deinit_InterruptDeactivationFails_ReturnsError( void )
{
    rtc_TimeState_t timeState;

    UtRtc_InitAdopt();
    Exti_Set_LineInactive_ExpectAndReturn( EXTI_LINE_RTC, EXTI_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Deinit() );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_TimeState( &timeState ) );
}


/**
 * \brief The Nvic refuses the deactivation while the Exti succeeds.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Deinit_NvicDeactivationFails_ReturnsError( void )
{
    UtRtc_InitAdopt();
    Exti_Set_LineInactive_ExpectAndReturn( EXTI_LINE_RTC, EXTI_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Deinit() );
}

/* ============================== TASK / ISR ================================= */

/**
 * \brief The cyclic task of a module that is not initialized does not read the flags.
 * \par Expected results
 * The alarm callback is not called although SR.ALRAF is set.
 */
void Ut_Rtc_Task_NotInitialized_DoesNothing( void )
{
    RTC->SR = RTC_SR_ALRAF;

    Rtc_Task();

    TEST_ASSERT_EQUAL( 0u, utRtc_AlarmCallbackCnt );
    TEST_ASSERT_EQUAL( 0u, ( RTC->SCR & RTC_SCR_CALRAF ) );
}


/**
 * \brief The cyclic task calls the alarm callback of a raised alarm flag and clears the flag.
 * \par Expected results
 * The callback is called once, SCR.CALRAF is written; without the flag nothing is called.
 */
void Ut_Rtc_Task_AlarmFlag_CallsCallbackAndClearsFlag( void )
{
    rtc_AlarmConfig_t alarmConfig = { UT_RTC_ALARM_DAY, UT_RTC_ALARM_HOUR, UT_RTC_ALARM_MINUTE, UT_RTC_ALARM_SECOND,
                                      RTC_ALARM_MASK_DAY, UtRtc_AlarmCallback };

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );

    Rtc_Task();
    TEST_ASSERT_EQUAL( 0u, utRtc_AlarmCallbackCnt );

    RTC->SR = RTC_SR_ALRAF;
    Rtc_Task();

    TEST_ASSERT_EQUAL( 1u, utRtc_AlarmCallbackCnt );
    TEST_ASSERT_EQUAL( RTC_SCR_CALRAF, ( RTC->SCR & RTC_SCR_CALRAF ) );
}


/**
 * \brief The interrupt handler registered at the Nvic calls the alarm callback.
 * \par Expected results
 * The handler is registered for the RTC line by \ref Rtc_Init, running it calls the alarm
 * callback once and writes SCR.CALRAF.
 */
void Ut_Rtc_Isr_AlarmFlag_CallsCallbackAndClearsFlag( void )
{
    rtc_AlarmConfig_t alarmConfig = { UT_RTC_ALARM_DAY, UT_RTC_ALARM_HOUR, UT_RTC_ALARM_MINUTE, UT_RTC_ALARM_SECOND,
                                      RTC_ALARM_MASK_DAY, UtRtc_AlarmCallback };

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );
    TEST_ASSERT_NOT_NULL( utRtc_Isr );

    RTC->SR = RTC_SR_ALRAF;
    utRtc_Isr();

    TEST_ASSERT_EQUAL( 1u, utRtc_AlarmCallbackCnt );
    TEST_ASSERT_EQUAL( RTC_SCR_CALRAF, ( RTC->SCR & RTC_SCR_CALRAF ) );
}


/**
 * \brief An alarm flag without a registered callback is cleared, nothing is called.
 * \par Expected results
 * SCR.CALRAF is written, the callback counter stays zero.
 */
void Ut_Rtc_Isr_AlarmFlagWithoutCallback_ClearsFlag( void )
{
    rtc_AlarmConfig_t alarmConfig = { UT_RTC_ALARM_DAY, UT_RTC_ALARM_HOUR, UT_RTC_ALARM_MINUTE, UT_RTC_ALARM_SECOND,
                                      RTC_ALARM_MASK_DAY, RTC_NULL_PTR };

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );

    RTC->SR = RTC_SR_ALRAF;
    utRtc_Isr();

    TEST_ASSERT_EQUAL( 0u, utRtc_AlarmCallbackCnt );
    TEST_ASSERT_EQUAL( RTC_SCR_CALRAF, ( RTC->SCR & RTC_SCR_CALRAF ) );
}


/**
 * \brief A timestamp flag is cleared by the handler.
 * \par Expected results
 * SCR.CTSF is written.
 */
void Ut_Rtc_Isr_TimestampFlag_ClearsFlag( void )
{
    UtRtc_InitAdopt();

    RTC->SR = RTC_SR_TSF;
    utRtc_Isr();

    TEST_ASSERT_EQUAL( RTC_SCR_CTSF, ( RTC->SCR & RTC_SCR_CTSF ) );
}

/* --------------------------------- Time ------------------------------------ */

/**
 * \brief Writing the calendar before \ref Rtc_Init is rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, nothing written.
 */
void Ut_Rtc_Set_DateTime_NotInitialized_ReturnsError( void )
{
    rtc_DateTime_t dateTime = { UT_RTC_YEAR, UT_RTC_MONTH, UT_RTC_DAY, RTC_WEEKDAY_WEDNESDAY,
                                UT_RTC_HOUR, UT_RTC_MINUTE, UT_RTC_SECOND, 0u };

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
}


/**
 * \brief A null date pointer is rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Set_DateTime_NullPtr_ReturnsError( void )
{
    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( RTC_NULL_PTR ) );
}


/**
 * \brief An invalid date (31st of April) is rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Set_DateTime_InvalidDate_ReturnsError( void )
{
    rtc_DateTime_t dateTime = { UT_RTC_YEAR, UT_RTC_MONTH_APRIL, UT_RTC_DAY_INVALID_APRIL,
                                RTC_WEEKDAY_WEDNESDAY, 0u, 0u, 0u, 0u };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
}


/**
 * \brief Every field is range checked: month 0 and 13, hour 24, minute 60, second 60,
 *        millisecond 1000, year 1999 and 2100.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned for each of them.
 */
void Ut_Rtc_Set_DateTime_FieldOutOfRange_ReturnsError( void )
{
    rtc_DateTime_t dateTime = { UT_RTC_YEAR, UT_RTC_MONTH, UT_RTC_DAY, RTC_WEEKDAY_WEDNESDAY,
                                UT_RTC_HOUR, UT_RTC_MINUTE, UT_RTC_SECOND, 0u };

    UtRtc_InitAdopt();

    dateTime.Month = UT_RTC_MONTH_ZERO;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
    dateTime.Month = UT_RTC_MONTH_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
    dateTime.Month = UT_RTC_MONTH;

    dateTime.Hour = UT_RTC_HOUR_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
    dateTime.Hour = UT_RTC_HOUR;

    dateTime.Minute = UT_RTC_MINUTE_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
    dateTime.Minute = UT_RTC_MINUTE;

    dateTime.Second = UT_RTC_SECOND_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
    dateTime.Second = UT_RTC_SECOND;

    dateTime.Millisecond = UT_RTC_MS_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
    dateTime.Millisecond = 0u;

    dateTime.Year = UT_RTC_YEAR_TOO_LOW;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
    dateTime.Year = UT_RTC_YEAR_TOO_HIGH;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
}


/**
 * \brief The 29th of February is accepted in a leap year of the 400 year rule (2000) and rejected
 *        in a year that is not a leap year (2023).
 * \par Expected results
 * \ref RTC_REQUEST_OK for 2000-02-29, \ref RTC_REQUEST_ERROR for 2023-02-29.
 */
void Ut_Rtc_Set_DateTime_LeapDay_AcceptedOnlyInLeapYear( void )
{
    rtc_DateTime_t dateTime = { UT_RTC_YEAR_LEAP_400, UT_RTC_MONTH_FEBRUARY, UT_RTC_DAY_FEB_29,
                                RTC_WEEKDAY_MONDAY, 0u, 0u, 0u, 0u };

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_DateTime( &dateTime ) );

    dateTime.Year = UT_RTC_YEAR_NOT_LEAP;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &dateTime ) );
}


/**
 * \brief A valid date is written and read back consistently, the weekday is recomputed by
 *        the module (the caller's WeekDay field is ignored).
 * \par Expected results
 * The readback date matches, WeekDay is \ref RTC_WEEKDAY_WEDNESDAY (2026-10-21).
 */
void Ut_Rtc_Set_DateTime_ValidDate_RoundTrips( void )
{
    rtc_DateTime_t setDateTime = { UT_RTC_YEAR, UT_RTC_MONTH, UT_RTC_DAY, RTC_WEEKDAY_MONDAY,
                                   UT_RTC_HOUR, UT_RTC_MINUTE, UT_RTC_SECOND, 0u };
    rtc_DateTime_t getDateTime;

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_DateTime( &setDateTime ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_DateTime( &getDateTime ) );
    TEST_ASSERT_EQUAL( UT_RTC_YEAR, getDateTime.Year );
    TEST_ASSERT_EQUAL( UT_RTC_MONTH, getDateTime.Month );
    TEST_ASSERT_EQUAL( UT_RTC_DAY, getDateTime.Day );
    TEST_ASSERT_EQUAL( RTC_WEEKDAY_WEDNESDAY, getDateTime.WeekDay );
    TEST_ASSERT_EQUAL( UT_RTC_HOUR, getDateTime.Hour );
    TEST_ASSERT_EQUAL( UT_RTC_MINUTE, getDateTime.Minute );
    TEST_ASSERT_EQUAL( UT_RTC_SECOND, getDateTime.Second );
}


/**
 * \brief The calendar write fails when the initialization mode is not entered.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned (INITF never rises, no model active), ICSR.INIT is cleared.
 */
void Ut_Rtc_Set_DateTime_InitModeTimeout_ReturnsError( void )
{
    rtc_DateTime_t setDateTime = { UT_RTC_YEAR, UT_RTC_MONTH, UT_RTC_DAY, RTC_WEEKDAY_MONDAY,
                                   UT_RTC_HOUR, UT_RTC_MINUTE, UT_RTC_SECOND, 0u };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &setDateTime ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->ICSR & RTC_ICSR_INIT ) );
}


/**
 * \brief The calendar write fails when the shadow registers do not synchronize.
 * \par Expected results
 * \ref Rtc_Set_DateTime returns \ref RTC_REQUEST_ERROR when ICSR.RSF stays cleared after the
 * initialization mode (the RTC clock does not run), the shadow registers still hold the old
 * calendar so the write can not be verified.
 */
void Ut_Rtc_Set_DateTime_ShadowNotSynchronized_ReturnsError( void )
{
    rtc_DateTime_t setDateTime = { UT_RTC_YEAR, UT_RTC_MONTH, UT_RTC_DAY, RTC_WEEKDAY_MONDAY,
                                   UT_RTC_HOUR, UT_RTC_MINUTE, UT_RTC_SECOND, 0u };

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel_NoSync ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DateTime( &setDateTime ) );
}


/**
 * \brief After the initialization mode the BYPSHAD bit is cleared before the module waits for
 *        RSF (the shadow registers are never synchronized in the bypass mode).
 * \note   Device errata bug AB#2596 (ES0568 Rev 4 2.7.1 "Calendar initialization may fail in case of
 *         consecutive INIT mode entry", the same item in ES0569, ES0618, ES0624, ES0625): the
 *         workaround clears BYPSHAD and waits for RSF after the initialization mode, the test proves
 *         it with a calendar written while BYPSHAD is set (RSF never rises in the model while the
 *         bit is set).
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, CR.BYPSHAD is cleared.
 */
void Ut_Rtc_Set_DateTime_BypassShadowSet_ClearsBypassAndSynchronizes( void )
{
    rtc_DateTime_t setDateTime = { UT_RTC_YEAR, UT_RTC_MONTH, UT_RTC_DAY, RTC_WEEKDAY_MONDAY,
                                   UT_RTC_HOUR, UT_RTC_MINUTE, UT_RTC_SECOND, 0u };

    UtRtc_InitAdopt();
    RTC->CR = RTC_CR_BYPSHAD;
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_DateTime( &setDateTime ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & RTC_CR_BYPSHAD ) );
}


/**
 * \brief The calendar is not read while the shadow registers are not synchronized.
 * \par Expected results
 * \ref Rtc_Get_DateTime returns \ref RTC_REQUEST_ERROR and leaves the output untouched when
 * ICSR.RSF is cleared.
 */
void Ut_Rtc_Get_DateTime_ShadowNotSynchronized_ReturnsErrorOutputUntouched( void )
{
    rtc_DateTime_t dateTime = { UT_RTC_YEAR, UT_RTC_MONTH, UT_RTC_DAY, RTC_WEEKDAY_MONDAY,
                                UT_RTC_HOUR, UT_RTC_MINUTE, UT_RTC_SECOND, 0u };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_DateTime( &dateTime ) );
    TEST_ASSERT_EQUAL( UT_RTC_YEAR, dateTime.Year );
    TEST_ASSERT_EQUAL( UT_RTC_SECOND, dateTime.Second );
}


/**
 * \brief A null pointer or a module that is not initialized is rejected by the calendar read.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned in both cases.
 */
void Ut_Rtc_Get_DateTime_NullPtrOrNotInitialized_ReturnsError( void )
{
    rtc_DateTime_t dateTime;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_DateTime( &dateTime ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_DateTime( RTC_NULL_PTR ) );
}


/**
 * \brief The sub-second register is converted to milliseconds with the PREDIV_S found in the
 *        adopted calendar.
 * \par Expected results
 * SSR = 127 with PREDIV_S = 255 reads as 500 ms.
 */
void Ut_Rtc_Get_DateTime_SubSecondRegister_ConvertsToMilliseconds( void )
{
    rtc_DateTime_t dateTime;

    RTC->PRER = ( ( UT_RTC_PREDIV_A_LSE << RTC_PRER_PREDIV_A_Pos ) | ( UT_RTC_PREDIV_S_LSE << RTC_PRER_PREDIV_S_Pos ) );
    UtRtc_InitAdopt();
    RTC->ICSR |= RTC_ICSR_RSF;
    RTC->SSR   = UT_RTC_SSR_HALF_SECOND;

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_DateTime( &dateTime ) );
    TEST_ASSERT_EQUAL( UT_RTC_MS_HALF_SECOND, dateTime.Millisecond );
}


/**
 * \brief A Unix timestamp of a known leap day is written and read back.
 * \par Expected results
 * \ref Rtc_Get_UnixTime returns the same value, the decoded calendar date is 2024-02-29.
 */
void Ut_Rtc_Set_UnixTime_Get_UnixTime_RoundTrips( void )
{
    rtc_UnixTime_t unixTime;
    rtc_DateTime_t dateTime;

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_UnixTime( UT_RTC_LEAP_UNIX_TIME ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_UnixTime( &unixTime ) );
    TEST_ASSERT_EQUAL( UT_RTC_LEAP_UNIX_TIME, unixTime );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_DateTime( &dateTime ) );
    TEST_ASSERT_EQUAL( UT_RTC_LEAP_YEAR, dateTime.Year );
    TEST_ASSERT_EQUAL( UT_RTC_LEAP_MONTH, dateTime.Month );
    TEST_ASSERT_EQUAL( UT_RTC_LEAP_DAY, dateTime.Day );
}


/**
 * \brief The Unix time of a null pointer or of a module that is not initialized is rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Get_UnixTime_NullPtrOrNotInitialized_ReturnsError( void )
{
    rtc_UnixTime_t unixTime;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_UnixTime( &unixTime ) );

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_UnixTime( RTC_NULL_PTR ) );
}


/**
 * \brief Locks in the Unix epoch weekday anchor (1970-01-01 is a Thursday) used by the
 *        weekday formula: 2000-01-06 is exactly 10962 days (a multiple of 7) after the epoch,
 *        so it reads back as a Thursday only if the epoch itself is correctly a Thursday.
 * \par Expected results
 * The decoded WeekDay is \ref RTC_WEEKDAY_THURSDAY.
 */
void Ut_Rtc_Set_UnixTime_EpochWeekMultiple_IsThursday( void )
{
    rtc_DateTime_t dateTime;

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_UnixTime( UT_RTC_EPOCH_ANCHOR_UNIX_TIME ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_DateTime( &dateTime ) );
    TEST_ASSERT_EQUAL( UT_RTC_EPOCH_ANCHOR_YEAR, dateTime.Year );
    TEST_ASSERT_EQUAL( UT_RTC_EPOCH_ANCHOR_MONTH, dateTime.Month );
    TEST_ASSERT_EQUAL( UT_RTC_EPOCH_ANCHOR_DAY, dateTime.Day );
    TEST_ASSERT_EQUAL( RTC_WEEKDAY_THURSDAY, dateTime.WeekDay );
}


/**
 * \brief The calendar state is reported only by an initialized module and only to a valid pointer.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR for a null pointer and for a module that is not initialized.
 */
void Ut_Rtc_Get_TimeState_NullPtrOrNotInitialized_ReturnsError( void )
{
    rtc_TimeState_t timeState;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_TimeState( &timeState ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_TimeState( RTC_NULL_PTR ) );
}


/**
 * \brief Requesting a one hour daylight saving addition sets CR.ADD1H, the subtraction sets
 *        CR.SUB1H, no adjustment writes nothing.
 * \par Expected results
 * RTC_CR_ADD1H / RTC_CR_SUB1H are set in the CR register, RTC_DST_NONE changes nothing.
 */
void Ut_Rtc_Set_DaylightSaving_AddSubNone_SetsRegisterBits( void )
{
    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_DaylightSaving( RTC_DST_NONE ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & ( RTC_CR_ADD1H | RTC_CR_SUB1H ) ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_DaylightSaving( RTC_DST_ADD_1H ) );
    TEST_ASSERT_EQUAL( RTC_CR_ADD1H, ( RTC->CR & RTC_CR_ADD1H ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_DaylightSaving( RTC_DST_SUB_1H ) );
    TEST_ASSERT_EQUAL( RTC_CR_SUB1H, ( RTC->CR & RTC_CR_SUB1H ) );
}


/**
 * \brief The daylight saving adjustment of a module that is not initialized is rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, CR stays zero.
 */
void Ut_Rtc_Set_DaylightSaving_NotInitialized_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_DaylightSaving( RTC_DST_ADD_1H ) );
    TEST_ASSERT_EQUAL( 0u, RTC->CR );
}

/* -------------------------------- Alarms ------------------------------------ */

/**
 * \brief A valid alarm configuration is written to ALRMAR (BCD digits of day / time) and left
 *        inactive.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, ALRMAR holds the BCD fields without a mask bit, ALRMASSR is
 * zero, \ref Rtc_Get_AlarmState reports \ref RTC_FUNCTION_INACTIVE (not activated yet).
 */
void Ut_Rtc_Set_Alarm_ValidConfig_WritesRegisters( void )
{
    rtc_AlarmConfig_t   alarmConfig = { UT_RTC_ALARM_DAY, UT_RTC_ALARM_HOUR, UT_RTC_ALARM_MINUTE, UT_RTC_ALARM_SECOND,
                                        RTC_ALARM_MASK_NONE, RTC_NULL_PTR };
    rtc_FunctionState_t alarmState;
    uint32_t            expected = ( ( UT_RTC_ALARM_DAY_TENS  << RTC_ALRMAR_DT_Pos  ) |
                                     ( UT_RTC_ALARM_DAY_ONES  << RTC_ALRMAR_DU_Pos  ) |
                                     ( UT_RTC_ALARM_HOUR_TENS << RTC_ALRMAR_HT_Pos  ) |
                                     ( UT_RTC_ALARM_HOUR_ONES << RTC_ALRMAR_HU_Pos  ) |
                                     ( UT_RTC_ALARM_MIN_TENS  << RTC_ALRMAR_MNT_Pos ) |
                                     ( UT_RTC_ALARM_MIN_ONES  << RTC_ALRMAR_MNU_Pos ) |
                                     ( UT_RTC_ALARM_SEC_TENS  << RTC_ALRMAR_ST_Pos  ) |
                                     ( UT_RTC_ALARM_SEC_ONES  << RTC_ALRMAR_SU_Pos  )    );

    UtRtc_InitAdopt();
    RTC->ALRMASSR = UT_RTC_INVALID_ITEM;
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );
    TEST_ASSERT_EQUAL( expected, RTC->ALRMAR );
    TEST_ASSERT_EQUAL( 0u, RTC->ALRMASSR );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_AlarmState( RTC_ALARM_A, &alarmState ) );
    TEST_ASSERT_EQUAL( RTC_FUNCTION_INACTIVE, alarmState );
}


/**
 * \brief Every alarm mask bit is mapped to the hardware mask bit, the weekday mask selects the
 *        weekday match.
 * \par Expected results
 * ALRMAR holds MSK1 .. MSK4 and WDSEL for the mask bits seconds / minutes / hours / day / weekday.
 */
void Ut_Rtc_Set_Alarm_AllMaskBits_SetsHardwareMasks( void )
{
    rtc_AlarmConfig_t alarmConfig = { UT_RTC_ALARM_DAY, UT_RTC_ALARM_HOUR, UT_RTC_ALARM_MINUTE, UT_RTC_ALARM_SECOND,
                                      ( RTC_ALARM_MASK_SECONDS | RTC_ALARM_MASK_MINUTES | RTC_ALARM_MASK_HOURS |
                                        RTC_ALARM_MASK_DAY | RTC_ALARM_MASK_WEEKDAY ),
                                      RTC_NULL_PTR };
    uint32_t          maskBits    = ( RTC_ALRMAR_MSK1 | RTC_ALRMAR_MSK2 | RTC_ALRMAR_MSK3 | RTC_ALRMAR_MSK4 |
                                      RTC_ALRMAR_WDSEL );

    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );
    TEST_ASSERT_EQUAL( maskBits, ( RTC->ALRMAR & maskBits ) );
}


/**
 * \brief The alarm can not be written while the write-allowed flag ALRAWF stays cleared.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned (no model active, ALRAWF never rises), ALRMAR is untouched.
 */
void Ut_Rtc_Set_Alarm_WriteFlagTimeout_ReturnsError( void )
{
    rtc_AlarmConfig_t alarmConfig = { UT_RTC_ALARM_DAY, UT_RTC_ALARM_HOUR, UT_RTC_ALARM_MINUTE, UT_RTC_ALARM_SECOND,
                                      RTC_ALARM_MASK_NONE, RTC_NULL_PTR };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );
    TEST_ASSERT_EQUAL( 0u, RTC->ALRMAR );
}


/**
 * \brief An out of range hour, minute or second, an unknown alarm id, a null configuration and a
 *        module that is not initialized are rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_Set_Alarm_InvalidParameters_ReturnsError( void )
{
    rtc_AlarmConfig_t alarmConfig = { 0u, UT_RTC_ALARM_HOUR, UT_RTC_ALARM_MINUTE, UT_RTC_ALARM_SECOND,
                                      RTC_ALARM_MASK_DAY, RTC_NULL_PTR };

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Alarm( RTC_ALARM_CNT, &alarmConfig ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Alarm( RTC_ALARM_A, RTC_NULL_PTR ) );

    alarmConfig.Hour = UT_RTC_HOUR_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );
    alarmConfig.Hour = UT_RTC_ALARM_HOUR;

    alarmConfig.Minute = UT_RTC_MINUTE_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );
    alarmConfig.Minute = UT_RTC_ALARM_MINUTE;

    alarmConfig.Second = UT_RTC_SECOND_INVALID;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Alarm( RTC_ALARM_A, &alarmConfig ) );
}


/**
 * \brief \ref Rtc_Set_AlarmActive / \ref Rtc_Set_AlarmInactive toggle the enable and the interrupt bit.
 * \par Expected results
 * CR.ALRAE and CR.ALRAIE follow the last call, \ref Rtc_Get_AlarmState follows the enable bit.
 */
void Ut_Rtc_Set_AlarmActive_Inactive_TogglesEnableBits( void )
{
    rtc_FunctionState_t alarmState;

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_AlarmActive( RTC_ALARM_A ) );
    TEST_ASSERT_EQUAL( ( RTC_CR_ALRAE | RTC_CR_ALRAIE ), ( RTC->CR & ( RTC_CR_ALRAE | RTC_CR_ALRAIE ) ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_AlarmState( RTC_ALARM_A, &alarmState ) );
    TEST_ASSERT_EQUAL( RTC_FUNCTION_ACTIVE, alarmState );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_AlarmInactive( RTC_ALARM_A ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & ( RTC_CR_ALRAE | RTC_CR_ALRAIE ) ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_AlarmState( RTC_ALARM_A, &alarmState ) );
    TEST_ASSERT_EQUAL( RTC_FUNCTION_INACTIVE, alarmState );
}


/**
 * \brief The alarm functions reject an unknown alarm id, a null pointer and a module that is not
 *        initialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, CR stays untouched.
 */
void Ut_Rtc_AlarmFunctions_InvalidParameters_ReturnError( void )
{
    rtc_FunctionState_t alarmState;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_AlarmActive( RTC_ALARM_A ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_AlarmInactive( RTC_ALARM_A ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_AlarmState( RTC_ALARM_A, &alarmState ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_AlarmActive( RTC_ALARM_CNT ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_AlarmInactive( RTC_ALARM_CNT ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_AlarmState( RTC_ALARM_CNT, &alarmState ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_AlarmState( RTC_ALARM_A, RTC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( 0u, RTC->CR );
}

/* ----------------------------- Wake-up timer -------------------------------- */

/**
 * \brief STM32C0 has no wake-up timer: every wake-up timer function returns an error and writes
 *        nothing.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR from all five functions (also for an initialized module), the flag output
 * is not written, CR stays zero.
 */
void Ut_Rtc_WakeUpTimerFunctions_AnyCall_ReturnError( void )
{
    rtc_FlagState_t wakeUpFlag = RTC_FLAG_ACTIVE;

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_WakeUpTimer( UT_RTC_INVALID_ITEM, RTC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_WakeUpTimerActive() );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_WakeUpTimerInactive() );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_WakeUpFlag( &wakeUpFlag ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_WakeUpFlagClear() );
    TEST_ASSERT_EQUAL( RTC_FLAG_ACTIVE, wakeUpFlag );
    TEST_ASSERT_EQUAL( 0u, RTC->CR );
}

/* ------------------------------- Timestamp ---------------------------------- */

/**
 * \brief The timestamp capture is configured and activated.
 * \par Expected results
 * CR.TSE is set, CR.TSEDGE follows the requested edge.
 */
void Ut_Rtc_Set_TimestampConfig_Active_SetsRegisterBits( void )
{
    rtc_TimestampConfig_t timestampConfig = { RTC_TS_EDGE_FALLING };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_TimestampConfig( &timestampConfig ) );
    TEST_ASSERT_EQUAL( RTC_CR_TSEDGE, ( RTC->CR & RTC_CR_TSEDGE ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_TimestampActive() );
    TEST_ASSERT_EQUAL( RTC_CR_TSE, ( RTC->CR & RTC_CR_TSE ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_TimestampInactive() );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & RTC_CR_TSE ) );

    timestampConfig.Edge = RTC_TS_EDGE_RISING;
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_TimestampConfig( &timestampConfig ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & RTC_CR_TSEDGE ) );
}


/**
 * \brief The timestamp functions reject a null pointer and a module that is not initialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, CR stays zero.
 */
void Ut_Rtc_TimestampFunctions_InvalidParameters_ReturnError( void )
{
    rtc_TimestampConfig_t timestampConfig = { RTC_TS_EDGE_FALLING };
    rtc_DateTime_t        dateTime;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_TimestampConfig( &timestampConfig ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_TimestampActive() );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_TimestampInactive() );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_Timestamp( &dateTime ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_TimestampConfig( RTC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_Timestamp( RTC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( 0u, RTC->CR );
}


/**
 * \brief A preset TSTR/TSDR (12:34:56, day 21) is decoded by \ref Rtc_Get_Timestamp.
 * \par Expected results
 * Hour / minute / second / day match the preset BCD fields, the year and the millisecond are zero.
 */
void Ut_Rtc_Get_Timestamp_PresetRegisters_DecodesFields( void )
{
    rtc_DateTime_t dateTime;

    UtRtc_InitAdopt();

    RTC->TSTR = ( UT_RTC_TS_HOUR_TENS << RTC_TR_HT_Pos ) | ( UT_RTC_TS_HOUR_ONES << RTC_TR_HU_Pos ) |
                ( UT_RTC_TS_MIN_TENS << RTC_TR_MNT_Pos ) | ( UT_RTC_TS_MIN_ONES << RTC_TR_MNU_Pos ) |
                ( UT_RTC_TS_SEC_TENS << RTC_TR_ST_Pos )  | ( UT_RTC_TS_SEC_ONES << RTC_TR_SU_Pos );
    RTC->TSDR = ( UT_RTC_TS_DAY_TENS << RTC_DR_DT_Pos ) | ( UT_RTC_TS_DAY_ONES << RTC_DR_DU_Pos );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_Timestamp( &dateTime ) );
    TEST_ASSERT_EQUAL( UT_RTC_HOUR, dateTime.Hour );
    TEST_ASSERT_EQUAL( UT_RTC_MINUTE, dateTime.Minute );
    TEST_ASSERT_EQUAL( UT_RTC_SECOND, dateTime.Second );
    TEST_ASSERT_EQUAL( UT_RTC_DAY, dateTime.Day );
    TEST_ASSERT_EQUAL( 0u, dateTime.Year );
    TEST_ASSERT_EQUAL( 0u, dateTime.Millisecond );
}

/* ------------------------------- Calibration -------------------------------- */

/**
 * \brief A positive calibration value is split into CALP (coarse +) and CALM (fine -).
 * \par Expected results
 * CALR.CALP is set, the readback calibration is close to the requested value (CALM rounding).
 */
void Ut_Rtc_Set_Calibration_Positive_RoundTrips( void )
{
    rtc_Calibration_ppb_t readBack;

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Calibration( UT_RTC_CALIB_POSITIVE_PPB ) );
    TEST_ASSERT_EQUAL( RTC_CALR_CALP, ( RTC->CALR & RTC_CALR_CALP ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_Calibration( &readBack ) );
    TEST_ASSERT_INT_WITHIN( UT_RTC_CALIB_TOLERANCE_PPB, UT_RTC_CALIB_POSITIVE_PPB, readBack );
}


/**
 * \brief A negative calibration value uses CALM only (no coarse addition).
 * \par Expected results
 * CALR.CALP stays clear, the readback calibration is negative.
 */
void Ut_Rtc_Set_Calibration_Negative_NoCoarseBit( void )
{
    rtc_Calibration_ppb_t readBack;

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Calibration( UT_RTC_CALIB_NEGATIVE_PPB ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CALR & RTC_CALR_CALP ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_Calibration( &readBack ) );
    TEST_ASSERT_TRUE( 0 > readBack );
}


/**
 * \brief A correction that is out of the hardware range is limited to the CALM field maximum, a
 *        positive correction above the coarse step is limited to zero CALM.
 * \par Expected results
 * -600000 ppb gives CALM = 511 without CALP, +600000 ppb gives CALP with CALM = 0.
 */
void Ut_Rtc_Set_Calibration_OutOfRange_IsLimited( void )
{
    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Calibration( UT_RTC_CALIB_TOO_NEGATIVE_PPB ) );
    TEST_ASSERT_EQUAL( UT_RTC_CALM_MAX, ( ( RTC->CALR & RTC_CALR_CALM_Msk ) >> RTC_CALR_CALM_Pos ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CALR & RTC_CALR_CALP ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Calibration( UT_RTC_CALIB_TOO_POSITIVE_PPB ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CALR & RTC_CALR_CALM_Msk ) );
    TEST_ASSERT_EQUAL( RTC_CALR_CALP, ( RTC->CALR & RTC_CALR_CALP ) );
}


/**
 * \brief The calibration is not written while a recalibration is pending (RECALPF).
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, CALR is untouched.
 */
void Ut_Rtc_Set_Calibration_RecalibrationPending_ReturnsError( void )
{
    UtRtc_InitAdopt();
    RTC->ICSR |= RTC_ICSR_RECALPF;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Calibration( UT_RTC_CALIB_POSITIVE_PPB ) );
    TEST_ASSERT_EQUAL( 0u, RTC->CALR );
}


/**
 * \brief The calibration functions reject a null pointer and a module that is not initialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_CalibrationFunctions_InvalidParameters_ReturnError( void )
{
    rtc_Calibration_ppb_t calibration;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Calibration( UT_RTC_CALIB_POSITIVE_PPB ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_Calibration( &calibration ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_Calibration( RTC_NULL_PTR ) );
}


/**
 * \brief A positive time shift sets SHIFTR.ADD1S and the sub-second part of the remaining
 *        second (PREDIV_S 255).
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, SHIFTR holds ADD1S and SUBFS = 128 for +500 ms.
 */
void Ut_Rtc_Set_TimeShift_Positive_SetsAdd1s( void )
{
    UtRtc_InitAdopt();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );
    RTC->PRER = ( UT_RTC_PREDIV_S_LSE << RTC_PRER_PREDIV_S_Pos );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_TimeShift( UT_RTC_SHIFT_MS ) );
    TEST_ASSERT_EQUAL( RTC_SHIFTR_ADD1S, ( RTC->SHIFTR & RTC_SHIFTR_ADD1S ) );
}


/**
 * \brief A negative time shift subtracts the sub-second part only (no ADD1S).
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, SHIFTR.ADD1S is clear and SUBFS = 64 for -250 ms with PREDIV_S 255.
 */
void Ut_Rtc_Set_TimeShift_Negative_SubtractsSubSecond( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;
    RTC->PRER = ( UT_RTC_PREDIV_S_LSE << RTC_PRER_PREDIV_S_Pos );
    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_TimeShift( UT_RTC_SHIFT_NEGATIVE_MS ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->SHIFTR & RTC_SHIFTR_ADD1S ) );
    TEST_ASSERT_EQUAL( UT_RTC_SHIFT_SUBFS_NEGATIVE,
                       ( ( RTC->SHIFTR & RTC_SHIFTR_SUBFS_Msk ) >> RTC_SHIFTR_SUBFS_Pos ) );
}


/**
 * \brief A shift of +500 ms with PREDIV_S 255 programs SUBFS = 128.
 * \par Expected results
 * SHIFTR.SUBFS is 128.
 */
void Ut_Rtc_Set_TimeShift_HalfSecond_ProgramsSubFs( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;
    RTC->PRER = ( UT_RTC_PREDIV_S_LSE << RTC_PRER_PREDIV_S_Pos );
    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_TimeShift( UT_RTC_SHIFT_MS ) );
    TEST_ASSERT_EQUAL( UT_RTC_SHIFT_SUBFS_POSITIVE,
                       ( ( RTC->SHIFTR & RTC_SHIFTR_SUBFS_Msk ) >> RTC_SHIFTR_SUBFS_Pos ) );
}


/**
 * \brief The time shift is refused while the reference clock detection is active and while a
 *        previous shift is pending, and by a module that is not initialized.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, SHIFTR is untouched.
 */
void Ut_Rtc_Set_TimeShift_RefClockActiveOrPending_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_TimeShift( UT_RTC_SHIFT_MS ) );

    UtRtc_InitAdopt();

    RTC->CR = RTC_CR_REFCKON;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_TimeShift( UT_RTC_SHIFT_MS ) );

    RTC->CR    = 0u;
    RTC->ICSR |= RTC_ICSR_SHPF;
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_TimeShift( UT_RTC_SHIFT_MS ) );
    TEST_ASSERT_EQUAL( 0u, RTC->SHIFTR );
}


/**
 * \brief Activating the reference clock input configures the RTC_REFIN pin as a digital input
 *        and sets CR.REFCKON; deactivating clears it.
 * \par Expected results
 * \ref Gpio_Init is called once with the input configuration of PB7, CR.REFCKON follows active / inactive.
 */
void Ut_Rtc_Set_ReferenceClockActive_Inactive_TogglesRefckon( void )
{
    static gpio_Config_t expected;
    rtc_Config_t         config;

    expected                = (gpio_Config_t){ 0 };
    expected.PortId         = GPIO_PORT_B;
    expected.PinId          = GPIO_PIN_ID_7;
    expected.PinMode        = GPIO_PIN_MODE_INPUT;
    expected.PinPull        = GPIO_PIN_PULL_NONE;
    expected.PinSpeed       = GPIO_PIN_SPEED_LOW;
    expected.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expected.PinAltFunction = GPIO_ALT_FUNC_0;
    expected.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR = RTC_ICSR_INITS;
    RTC->PRER = ( UT_RTC_PREDIV_S_LSE << RTC_PRER_PREDIV_S_Pos );
    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_ReferenceClockActive( RTC_REFIN_PIN_PB7 ) );
    TEST_ASSERT_EQUAL( RTC_CR_REFCKON, ( RTC->CR & RTC_CR_REFCKON ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_ReferenceClockInactive() );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & RTC_CR_REFCKON ) );
}


/**
 * \brief The reference clock detection needs PREDIV_S = 255: a calendar with other prescalers
 *        (HSE divided source) refuses it before the pin is configured.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, \ref Gpio_Init is not called, CR.REFCKON stays clear.
 */
void Ut_Rtc_Set_ReferenceClockActive_OtherPrescaler_ReturnsError( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    config.ClkSrc = RTC_CLK_SRC_HSE_DIV;

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_ERROR );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RTC_HSE_DIV32, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &( rcc_FunctionState_t ){ RCC_FUNCTION_ACTIVE } );
    Rcc_Set_RtcClkSource_ExpectAndReturn( RCC_RTC_CLK_SOURCE_HSE_DIV, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTC_HSE_DIV32, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTCAPB, RCC_REQUEST_OK );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtRtc_HwModel ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_ReferenceClockActive( RTC_REFIN_PIN_PB7 ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & RTC_CR_REFCKON ) );
}


/**
 * \brief The reference clock functions of a module that is not initialized and an unused pin are
 *        rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, CR stays zero.
 */
void Ut_Rtc_ReferenceClockFunctions_InvalidState_ReturnError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_ReferenceClockActive( RTC_REFIN_PIN_PB7 ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_ReferenceClockInactive() );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_ReferenceClockActive( RTC_REFIN_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( 0u, RTC->CR );
}

/* ---------------------------------- Output ---------------------------------- */

/**
 * \brief The alarm output on RTC_OUT1 (PA4 of the small packages) sets OSEL for the alarm A and
 *        leaves OUT2EN clear; the Gpio module is not used.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, CR.OSEL selects the alarm A, CR.OUT2EN and CR.COE are clear.
 */
void Ut_Rtc_Set_Output_AlarmOnOut1_SetsOselWithoutOut2( void )
{
    rtc_OutputConfig_t outputConfig = { RTC_OUT1_PIN_PA4, RTC_OUTPUT_ALARM };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Output( &outputConfig ) );
    TEST_ASSERT_EQUAL( RTC_CR_OSEL_0, ( RTC->CR & RTC_CR_OSEL_Msk ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & ( RTC_CR_OUT2EN | RTC_CR_COE ) ) );
}


/**
 * \brief The calibration output sets COE.
 * \par Expected results
 * CR.COE is set, CR.OSEL is clear.
 */
void Ut_Rtc_Set_Output_CalibrationOnOut1_SetsCoe( void )
{
    rtc_OutputConfig_t outputConfig = { RTC_OUT1_PIN_PA4, RTC_OUTPUT_CALIBRATION };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Output( &outputConfig ) );
    TEST_ASSERT_EQUAL( RTC_CR_COE, ( RTC->CR & RTC_CR_COE ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & RTC_CR_OSEL_Msk ) );
}


/**
 * \brief The alarm output on RTC_OUT2 (PA4 of the packages from 48 pins) sets OUT2EN and OSEL.
 * \par Expected results
 * CR.OUT2EN is set, CR.OSEL selects the alarm A (lines without the item: test ignored).
 */
void Ut_Rtc_Set_Output_AlarmOnOut2_SetsOut2En( void )
{
#if defined(UT_RTC_PINS_48)
    rtc_OutputConfig_t outputConfig = { RTC_OUT2_PIN_PA4, RTC_OUTPUT_ALARM };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Output( &outputConfig ) );
    TEST_ASSERT_EQUAL( RTC_CR_OUT2EN, ( RTC->CR & RTC_CR_OUT2EN ) );
    TEST_ASSERT_EQUAL( RTC_CR_OSEL_0, ( RTC->CR & RTC_CR_OSEL_Msk ) );
#else
    TEST_IGNORE_MESSAGE( "RTC_OUT2 / RTC_OUT1 on PC13 exist on the packages from 48 pins only (not STM32C011)" );
#endif
}


/**
 * \brief The output on RTC_OUT1 of PC13 (packages from 48 pins) sets the signal without OUT2EN.
 * \par Expected results
 * CR.COE is set, CR.OUT2EN is clear (lines without the item: test ignored).
 */
void Ut_Rtc_Set_Output_CalibrationOnPc13_SetsCoeWithoutOut2( void )
{
#if defined(UT_RTC_PINS_48)
    rtc_OutputConfig_t outputConfig = { RTC_OUT1_PIN_PC13, RTC_OUTPUT_CALIBRATION };

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Output( &outputConfig ) );
    TEST_ASSERT_EQUAL( RTC_CR_COE, ( RTC->CR & RTC_CR_COE ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & RTC_CR_OUT2EN ) );
#else
    TEST_IGNORE_MESSAGE( "RTC_OUT1 on PC13 exists on the packages from 48 pins only (not STM32C011)" );
#endif
}


/**
 * \brief The disabled signal with a pin clears OSEL and COE; the unused pin clears the whole output
 *        function (OSEL, COE, OUT2EN) regardless of the signal.
 * \par Expected results
 * CR.OSEL and CR.COE are clear after the disabled signal, CR.OUT2EN is clear after the unused pin.
 */
void Ut_Rtc_Set_Output_DisabledOrUnusedPin_ClearsOutputBits( void )
{
    rtc_OutputConfig_t disabled = { RTC_OUT1_PIN_PA4, RTC_OUTPUT_DISABLED };
    rtc_OutputConfig_t unused   = { RTC_OUT_PIN_UNUSED, RTC_OUTPUT_ALARM };

    UtRtc_InitAdopt();

    RTC->CR = ( RTC_CR_OSEL_Msk | RTC_CR_COE | RTC_CR_OUT2EN );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Output( &disabled ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & ( RTC_CR_OSEL_Msk | RTC_CR_COE | RTC_CR_OUT2EN ) ) );

    RTC->CR = ( RTC_CR_OSEL_Msk | RTC_CR_COE | RTC_CR_OUT2EN );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_Output( &unused ) );
    TEST_ASSERT_EQUAL( 0u, ( RTC->CR & ( RTC_CR_OSEL_Msk | RTC_CR_COE | RTC_CR_OUT2EN ) ) );
}


/**
 * \brief An unknown pin item, a null pointer and a module that is not initialized are rejected.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, CR is untouched.
 */
void Ut_Rtc_Set_Output_InvalidParameters_ReturnsError( void )
{
    rtc_OutputConfig_t outputConfig = { (rtc_OutputPin_t)UT_RTC_INVALID_ITEM, RTC_OUTPUT_ALARM };

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Output( &outputConfig ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Output( &outputConfig ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_Output( RTC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( 0u, RTC->CR );
}

/* ----------------------------- Backup registers ----------------------------- */

/**
 * \brief The backup register count is the number of the PWR backup registers.
 * \par Expected results
 * 4 is returned without a call of the Pwr module, a null pointer is rejected.
 */
void Ut_Rtc_Get_BackupRegisterCount_ValidPtr_ReturnsPwrRegisterCount( void )
{
    rtc_BackupCnt_t registerCnt;

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_BackupRegisterCount( &registerCnt ) );
    TEST_ASSERT_EQUAL( UT_RTC_BACKUP_CNT, registerCnt );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_BackupRegisterCount( RTC_NULL_PTR ) );
}


/**
 * \brief Writing a backup register is forwarded to the Pwr module.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned when Pwr accepts the write.
 */
void Ut_Rtc_Set_BackupRegister_ValidIndex_ForwardsToPwr( void )
{
    Pwr_Set_BackupRegister_ExpectAndReturn( PWR_BACKUP_REG_2, UT_RTC_BACKUP_DATA, PWR_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_BackupRegister( UT_RTC_BACKUP_INDEX, UT_RTC_BACKUP_DATA ) );
}


/**
 * \brief An invalid index and a value wider than 16 bits are rejected before the Pwr module is
 *        called, a failure of the Pwr module is reported.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR in the three cases.
 */
void Ut_Rtc_Set_BackupRegister_InvalidIndexOrDataOrPwrError_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_BackupRegister( UT_RTC_BACKUP_INDEX_INVALID, UT_RTC_BACKUP_DATA ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_BackupRegister( UT_RTC_BACKUP_INDEX, UT_RTC_BACKUP_DATA_TOO_WIDE ) );

    Pwr_Set_BackupRegister_ExpectAndReturn( PWR_BACKUP_REG_2, UT_RTC_BACKUP_DATA, PWR_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_BackupRegister( UT_RTC_BACKUP_INDEX, UT_RTC_BACKUP_DATA ) );
}


/**
 * \brief Reading a backup register is forwarded to the Pwr module.
 * \par Expected results
 * The value Pwr returns is passed through unchanged.
 */
void Ut_Rtc_Get_BackupRegister_ValidIndex_ForwardsToPwr( void )
{
    rtc_BackupData_t data;

    Pwr_Get_BackupRegister_ExpectAndReturn( PWR_BACKUP_REG_2, RTC_NULL_PTR, PWR_REQUEST_OK );
    Pwr_Get_BackupRegister_IgnoreArg_data();
    Pwr_Get_BackupRegister_ReturnThruPtr_data( &( pwr_BackupData_t ){ UT_RTC_BACKUP_DATA_READ } );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_BackupRegister( UT_RTC_BACKUP_INDEX, &data ) );
    TEST_ASSERT_EQUAL( UT_RTC_BACKUP_DATA_READ, data );
}


/**
 * \brief An invalid index and a null pointer are rejected before the Pwr module is called, a
 *        failure of the Pwr module is reported and leaves the output untouched.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR in the three cases.
 */
void Ut_Rtc_Get_BackupRegister_InvalidIndexOrPtrOrPwrError_ReturnsError( void )
{
    rtc_BackupData_t data = UT_RTC_BACKUP_DATA;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_BackupRegister( UT_RTC_BACKUP_INDEX_INVALID, &data ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_BackupRegister( UT_RTC_BACKUP_INDEX, RTC_NULL_PTR ) );

    Pwr_Get_BackupRegister_ExpectAndReturn( PWR_BACKUP_REG_2, RTC_NULL_PTR, PWR_REQUEST_ERROR );
    Pwr_Get_BackupRegister_IgnoreArg_data();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_BackupRegister( UT_RTC_BACKUP_INDEX, &data ) );
    TEST_ASSERT_EQUAL( UT_RTC_BACKUP_DATA, data );
}

/* ------------------------------- Interrupts ---------------------------------- */

/**
 * \brief The interrupt priority is forwarded to Nvic and cached.
 * \par Expected results
 * \ref Rtc_Get_IrqPriority returns the value last applied.
 */
void Ut_Rtc_Set_IrqPriority_Get_IrqPriority_CachesValue( void )
{
    rtc_IrqPrio_t irqPriority;

    UtRtc_InitAdopt();

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, UT_RTC_IRQ_PRIO_NEW, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Set_IrqPriority( UT_RTC_IRQ_PRIO_NEW ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL( UT_RTC_IRQ_PRIO_NEW, irqPriority );
}


/**
 * \brief A priority rejected by the Nvic is not cached.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, \ref Rtc_Get_IrqPriority still returns the priority of the Init.
 */
void Ut_Rtc_Set_IrqPriority_NvicRejects_ReturnsErrorKeepsValue( void )
{
    rtc_IrqPrio_t irqPriority;

    UtRtc_InitAdopt();

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, UT_RTC_IRQ_PRIO_NEW, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_IrqPriority( UT_RTC_IRQ_PRIO_NEW ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL( UT_RTC_IRQ_PRIO, irqPriority );
}


/**
 * \brief The interrupt priority functions reject a module that is not initialized and a null pointer.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, the Nvic is not called.
 */
void Ut_Rtc_IrqPriorityFunctions_InvalidState_ReturnError( void )
{
    rtc_IrqPrio_t irqPriority;

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Set_IrqPriority( UT_RTC_IRQ_PRIO_NEW ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_IrqPriority( &irqPriority ) );

    UtRtc_InitAdopt();

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_Get_IrqPriority( RTC_NULL_PTR ) );
}

/* ---------------------------------- Pins ------------------------------------- */

/**
 * \brief The timestamp pin is taken over by the RTC, there is nothing to configure.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned, the Gpio module is not called.
 */
void Ut_Rtc_InitTimestampGpio_Call_ReturnsOkWithoutGpio( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_InitTimestampGpio() );
}


/**
 * \brief The unused and an unknown output pin item are rejected without calling Gpio.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, no mock is called.
 */
void Ut_Rtc_InitOutputGpio_UnusedOrUnknownPin_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_InitOutputGpio( RTC_OUT_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_InitOutputGpio( (rtc_OutputPin_t)UT_RTC_INVALID_ITEM ) );
}


/**
 * \brief A valid output pin item is accepted, the RTC drives the pin by itself.
 * \par Expected results
 * \ref RTC_REQUEST_OK is returned for the pins of the device line, the Gpio module is not called.
 */
void Ut_Rtc_InitOutputGpio_ValidPin_ReturnsOkWithoutGpio( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_InitOutputGpio( RTC_OUT1_PIN_PA4 ) );
#if defined(UT_RTC_PINS_48)
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_InitOutputGpio( RTC_OUT1_PIN_PC13 ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_InitOutputGpio( RTC_OUT2_PIN_PA4 ) );
#endif
}


/**
 * \brief The unused and an unknown reference input pin item are rejected without calling Gpio.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned, no mock is called.
 */
void Ut_Rtc_InitRefInGpio_UnusedOrUnknownPin_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_InitRefInGpio( RTC_REFIN_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_InitRefInGpio( (rtc_RefInPin_t)UT_RTC_INVALID_ITEM ) );
}


/**
 * \brief A valid reference input pin item configures the GPIO as a digital input, no pull.
 * \par Expected results
 * \ref Gpio_Init is called once with the matching port / pin (PB7, PB15 on the packages from 48 pins).
 */
void Ut_Rtc_InitRefInGpio_ValidPin_CallsGpioInit( void )
{
    static gpio_Config_t expected;

    expected                = (gpio_Config_t){ 0 };
    expected.PortId         = GPIO_PORT_B;
    expected.PinId          = GPIO_PIN_ID_7;
    expected.PinMode        = GPIO_PIN_MODE_INPUT;
    expected.PinPull        = GPIO_PIN_PULL_NONE;
    expected.PinSpeed       = GPIO_PIN_SPEED_LOW;
    expected.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expected.PinAltFunction = GPIO_ALT_FUNC_0;
    expected.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_InitRefInGpio( RTC_REFIN_PIN_PB7 ) );

#if defined(UT_RTC_PINS_48)
    expected.PinId = GPIO_PIN_ID_15;

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_InitRefInGpio( RTC_REFIN_PIN_PB15 ) );
#endif
}


/**
 * \brief A configuration rejected by the Gpio module is reported.
 * \par Expected results
 * \ref RTC_REQUEST_ERROR is returned.
 */
void Ut_Rtc_InitRefInGpio_GpioRejects_ReturnsError( void )
{
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RTC_REQUEST_ERROR, Rtc_InitRefInGpio( RTC_REFIN_PIN_PB7 ) );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief RegMem HW model: mirrors ICSR.INIT into ICSR.INITF (RSF is cleared in the initialization
 *        mode and set again after it, but never while CR.BYPSHAD is set) and the alarm enable
 *        bit (CR.ALRAE) into its ready flag (ICSR.ALRAWF), the same "enable -> ready flag"
 *        pattern as the Wwdg module tests.
 */
static void UtRtc_HwModel( void )
{
    uint32_t cr   = RTC->CR;
    uint32_t icsr = RTC->ICSR;

    if( 0u != ( icsr & RTC_ICSR_INIT ) )
    {
        icsr |= RTC_ICSR_INITF;
        icsr &= ~RTC_ICSR_RSF;
    }
    else
    {
        icsr &= ~RTC_ICSR_INITF;

        if( 0u == ( cr & RTC_CR_BYPSHAD ) )
        {
            icsr |= RTC_ICSR_RSF;
        }
        else
        {
            icsr &= ~RTC_ICSR_RSF;
        }
    }

    if( 0u == ( cr & RTC_CR_ALRAE ) )
    {
        icsr |= RTC_ICSR_ALRAWF;
    }
    else
    {
        icsr &= ~RTC_ICSR_ALRAWF;
    }

    RTC->ICSR = icsr;
}


/**
 * \brief RegMem HW model of an RTC whose clock does not run: ICSR.INIT is mirrored into
 *        ICSR.INITF, ICSR.RSF is never set.
 */
static void UtRtc_HwModel_NoSync( void )
{
    uint32_t icsr = RTC->ICSR;

    if( 0u != ( icsr & RTC_ICSR_INIT ) )
    {
        icsr |= RTC_ICSR_INITF;
    }
    else
    {
        icsr &= ~RTC_ICSR_INITF;
    }

    icsr &= ~RTC_ICSR_RSF;

    RTC->ICSR = icsr;
}


/**
 * \brief Fills a configuration with the LSE / default-date values plus the test IRQ priority.
 */
static void UtRtc_FillDefaultConfig( rtc_Config_t * const config )
{
    (void)Rtc_Get_DefaultConfig( config );
    config->IrqPriority = UT_RTC_IRQ_PRIO;
}


/**
 * \brief Expects the clock source and clock state reads of \ref Rtc_Init for a running clock
 *        of the given source and the enable of the APB interface clock.
 *
 * \param clkSource [in]: Clock source reported by the Rcc module
 * \param periphId  [in]: Periph id of the clock source whose state is read
 */
static void UtRtc_ExpectClockRunning( rcc_Rtc_ClkSource_t clkSource,
                                      rcc_PeriphId_t      periphId )
{
    /* CMock keeps the ReturnThruPtr pointer until the call, so the values must outlive this function */
    static rcc_Rtc_ClkSource_t  srcValue;
    static rcc_FunctionState_t  stateValue;

    srcValue   = clkSource;
    stateValue = RCC_FUNCTION_ACTIVE;

    Rcc_Get_RtcClkSource_ExpectAndReturn( RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_RtcClkSource_IgnoreArg_clkSource();
    Rcc_Get_RtcClkSource_ReturnThruPtr_clkSource( &srcValue );
    Rcc_Get_PeriphState_ExpectAndReturn( periphId, RTC_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &stateValue );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RTCAPB, RCC_REQUEST_OK );
}


/**
 * \brief Expects the interrupt setup of \ref Rtc_Init (the handler registration is captured by
 *        the stub of \ref setUp).
 *
 * \param irqPriority [in]: Priority passed to the Nvic
 */
static void UtRtc_ExpectIrqSetup( uint32_t irqPriority )
{
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, irqPriority, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_RTC, NVIC_REQUEST_OK );
    Exti_Set_LineActive_ExpectAndReturn( EXTI_LINE_RTC, &utRtc_LineConfig, EXTI_REQUEST_OK );
}


/**
 * \brief Initializes the module through the simplest path (adopt a running calendar), used as
 *        a precondition by the tests that only exercise a function past \ref Rtc_Init.
 */
static void UtRtc_InitAdopt( void )
{
    rtc_Config_t config;

    UtRtc_FillDefaultConfig( &config );
    RTC->ICSR |= RTC_ICSR_INITS;

    UtRtc_ExpectClockRunning( RCC_RTC_CLK_SOURCE_LSE, RCC_PERIPH_RTC_LSE );
    UtRtc_ExpectIrqSetup( UT_RTC_IRQ_PRIO );

    TEST_ASSERT_EQUAL( RTC_REQUEST_OK, Rtc_Init( &config ) );
}


/**
 * \brief Alarm callback of the tests, counts its calls.
 */
static void UtRtc_AlarmCallback( void )
{
    utRtc_AlarmCallbackCnt++;
}


/**
 * \brief Stub of Nvic_Set_PeriphIrq_Handler: stores the handler the module registers for the RTC line.
 *
 * \param irqId      [in]: Interrupt line
 * \param irqHandler [in]: Registered handler
 * \param callCnt    [in]: Call counter of the mock (unused)
 * \return \ref NVIC_REQUEST_OK
 */
static nvic_RequestState_t UtRtc_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                      const nvic_IsrCallback_t irqHandler,
                                                      int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_RTC, irqId );
    TEST_ASSERT_NOT_NULL( irqHandler );

    utRtc_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}

/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */
