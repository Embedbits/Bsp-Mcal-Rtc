/**
 * \author Mr.Nobody
 * \file Rtc_Reg.h
 * \ingroup Rtc
 * \brief Rtc module Reg component header file.
 *
 * This component contains functionality for register operations. It is private to the
 * module (the register access is not shared with other modules). Register and bit field
 * names match the RTC_TypeDef of the CMSIS device headers of STM32H7. Two RTC variants:
 * - the older RTC of STM32H72x / H73x / H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757
 *   (RM0468, RM0433, RM0399): RTC_ISR holds the initialization / status bits and the event
 *   flags (the flags are cleared by writing 0), RTC_OR.RTC_OUT_RMP routes the output to PB2;
 * - the RTC of STM32H7A3 / H7B0 / H7B3 and STM32H7R / STM32H7S (RM0455, RM0477): RTC_ICSR,
 *   RTC_SR and RTC_SCR, RTC_CR.OUT2EN.
 * The register roles below (status register, event register, output enable) hide the
 * difference from Rtc.c. The tamper and backup registers (TAMP, or inside the older RTC) belong
 * to the Tamp module, the privilege / configuration registers are not used.
 *
 */

#ifndef RTC_REG_RTC_REG_H
#define RTC_REG_RTC_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Rtc_Types.h"                      /* Module types definition        */
#include "Gpio_Types.h"                     /* gpio_PortId_t / gpio_PinId_t   */
#include "Stm32.h"                          /* RTC variant (RTC_ICSR_INITF)   */
/* ============================= TYPEDEFS =================================== */

/** \brief List of RTC registers accessed by the module. */
typedef enum
{
    RTC_REG_TR       = 0u, /**< RTC time register                   */
    RTC_REG_DR           , /**< RTC date register                   */
    RTC_REG_SSR          , /**< RTC sub second register             */
#if defined(RTC_ICSR_INITF)
    RTC_REG_ICSR         , /**< RTC initialization control / status */
#else
    RTC_REG_ISR          , /**< RTC initialization / status / flags */
#endif
    RTC_REG_PRER         , /**< RTC prescaler register              */
    RTC_REG_WUTR         , /**< RTC wake-up timer register          */
    RTC_REG_CR           , /**< RTC control register                */
    RTC_REG_WPR          , /**< RTC write protection register       */
    RTC_REG_CALR         , /**< RTC calibration register            */
    RTC_REG_SHIFTR       , /**< RTC shift control register          */
    RTC_REG_TSTR         , /**< RTC time-stamp time register        */
    RTC_REG_TSDR         , /**< RTC time-stamp date register        */
    RTC_REG_TSSSR        , /**< RTC time-stamp sub second register  */
    RTC_REG_ALRMAR       , /**< RTC alarm A register                */
    RTC_REG_ALRMASSR     , /**< RTC alarm A sub second register     */
    RTC_REG_ALRMBR       , /**< RTC alarm B register                */
    RTC_REG_ALRMBSSR     , /**< RTC alarm B sub second register     */
#if defined(RTC_ICSR_INITF)
    RTC_REG_SR           , /**< RTC status register                 */
    RTC_REG_SCR          , /**< RTC status clear register           */
#else
    RTC_REG_OR           , /**< RTC option register                 */
#endif
    RTC_REG_CNT            /**< Count of available RTC registers    */
}   rtc_RegId_t;


/** \brief One row of the RTC_OUT2 pin lookup table (GPIO location + alternate function). */
typedef struct
{
    rtc_OutputPin_t    PinItem;  /**< The enum item this row describes */
    gpio_PortId_t      GpioPort; /**< GPIO port of the pin             */
    gpio_PinId_t       GpioPin;  /**< GPIO pin number                  */
    gpio_AltFunction_t AltFunc;  /**< Alternate function of the pin    */
}   rtc_OutputPinInfo_t;


/** \brief One row of the RTC_REFIN pin lookup table (same shape as \ref rtc_OutputPinInfo_t). */
typedef struct
{
    rtc_RefInPin_t     PinItem;
    gpio_PortId_t      GpioPort;
    gpio_PinId_t       GpioPin;
    gpio_AltFunction_t AltFunc;
}   rtc_RefInPinInfo_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/**
 * \brief Register roles of the two RTC variants: the status register (initialization, write
 *        flags, shadow register synchronization), the event register (alarm, wake-up and
 *        timestamp flags, cleared by \ref Rtc_Reg_Set_EventClear) and the RTC_OUT2 enable.
 */
#if defined(RTC_ICSR_INITF)
#define RTC_REG_STATUS                   ( RTC_REG_ICSR )
#define RTC_STATUS_INITS                 ( RTC_ICSR_INITS )
#define RTC_STATUS_RSF                   ( RTC_ICSR_RSF )
#if defined(RTC_ICSR_ALRAWF)
#define RTC_STATUS_ALRAWF                ( RTC_ICSR_ALRAWF )
#define RTC_STATUS_ALRBWF                ( RTC_ICSR_ALRBWF )
#endif /* STM32H7R / STM32H7S: no alarm write flags, the alarm is written once ALRxE is cleared */
#define RTC_STATUS_WUTWF                 ( RTC_ICSR_WUTWF )
#define RTC_STATUS_SHPF                  ( RTC_ICSR_SHPF )
#define RTC_STATUS_RECALPF               ( RTC_ICSR_RECALPF )
#define RTC_REG_EVENT                    ( RTC_REG_SR )
#define RTC_EVENT_ALRAF                  ( RTC_SR_ALRAF )
#define RTC_EVENT_ALRBF                  ( RTC_SR_ALRBF )
#define RTC_EVENT_WUTF                   ( RTC_SR_WUTF )
#define RTC_EVENT_TSF                    ( RTC_SR_TSF )
#define RTC_REG_OUT2                     ( RTC_REG_CR )
#define RTC_OUT2_ENABLE                  ( RTC_CR_OUT2EN )
#else
#define RTC_REG_STATUS                   ( RTC_REG_ISR )
#define RTC_STATUS_INITS                 ( RTC_ISR_INITS )
#define RTC_STATUS_RSF                   ( RTC_ISR_RSF )
#define RTC_STATUS_ALRAWF                ( RTC_ISR_ALRAWF )
#define RTC_STATUS_ALRBWF                ( RTC_ISR_ALRBWF )
#define RTC_STATUS_WUTWF                 ( RTC_ISR_WUTWF )
#define RTC_STATUS_SHPF                  ( RTC_ISR_SHPF )
#define RTC_STATUS_RECALPF               ( RTC_ISR_RECALPF )
#define RTC_REG_EVENT                    ( RTC_REG_ISR )
#define RTC_EVENT_ALRAF                  ( RTC_ISR_ALRAF )
#define RTC_EVENT_ALRBF                  ( RTC_ISR_ALRBF )
#define RTC_EVENT_WUTF                   ( RTC_ISR_WUTF )
#define RTC_EVENT_TSF                    ( RTC_ISR_TSF )
#define RTC_REG_OUT2                     ( RTC_REG_OR )
#define RTC_OUT2_ENABLE                  ( RTC_OR_OUT_RMP )
#endif /* RTC_ICSR_INITF */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                        Rtc_Reg_Set_RegBit         ( rtc_RegId_t regId, uint32_t bitMask );
void                        Rtc_Reg_Reset_RegBit       ( rtc_RegId_t regId, uint32_t bitMask );
uint32_t                    Rtc_Reg_Get_RegBit         ( rtc_RegId_t regId, uint32_t bitMask );

void                        Rtc_Reg_Set_RegVal         ( rtc_RegId_t regId, uint32_t regMask, uint32_t regValue );
uint32_t                    Rtc_Reg_Get_RegVal         ( rtc_RegId_t regId, uint32_t regMask );

/* ----------------------------- Write protection ---------------------------- */

void                        Rtc_Reg_Unlock             ( void );
void                        Rtc_Reg_Lock               ( void );

rtc_RequestState_t          Rtc_Reg_EnterInitMode      ( void );
void                        Rtc_Reg_ExitInitMode       ( void );

/* ------------------------------- Event flags -------------------------------- */

void                        Rtc_Reg_Set_EventClear     ( uint32_t eventMask );

/* ----------------------------- Pin lookup tables ---------------------------- */

rtc_RequestState_t          Rtc_Reg_Get_OutputPinInfo  ( rtc_OutputPin_t pinItem,
                                                         const rtc_OutputPinInfo_t * * const info );
rtc_RequestState_t          Rtc_Reg_Get_RefInPinInfo   ( rtc_RefInPin_t pinItem,
                                                         const rtc_RefInPinInfo_t * * const info );

#ifdef __cplusplus
}
#endif

#endif /* RTC_REG_RTC_REG_H */
