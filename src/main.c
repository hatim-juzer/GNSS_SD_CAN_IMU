/*
* main_uart_mqtt.c (v11) - SIM7600G-H on LPUART2: GNSS parsing + MQTT publish to the cloud
*                          + ASM330LHH IMU on LPSPI1 (the IMU main.c, unchanged)
*
* Peripheral map (v11):
*   LPUART2 = SIM7600G-H (GNSS + MQTT)      MCU TX PTC15 -> module RXD, MCU RX PTC16 <- module TXD
*   LPUART3 = USB-UART TTL to the laptop    console: GNSS / NET / JSON / PUB / MQTT / IMU lines
*   LPSPI1  = IMU (ASM330LHH, STEVAL-MKI193V1) on PTB14..PTB17, chip select by the LPSPI1 PCS pin
*             (exactly as in the IMU main.c, no GPIO chip select)
*   SD card: removed completely (no FatFs, no LOG.CSV, no CSV lines).
*
* v14: CAN = EVERY ID the vehicle sends (only the CAN parts changed, marked "v14"):
*   - no fixed ID list any more: each new CAN ID (11-bit and 29-bit) gets its own "latest frame" slot,
*     up to MAX_CAN_IDS (48) different IDs. Every 5 s the latest frame of every ID that sent something
*     goes to CAN.CSV, to the console (CANROW) and to the cloud as one CAN JSON, with "cnt" = frames of
*     that ID in those 5 s (cnt / 5 = rate in Hz).
*   - 16 RX mailboxes instead of 4 (more frames buffered while the SIM7600 / IMU code runs);
*     the last CAN_EXT_RX_MB (4) of them receive 29-bit IDs. Mailboxes that fail to configure are skipped
*     and counted ("# CAN ... mbs=16/16" at start-up, g_canMbOk / g_canMbFail). *   - CAN JSON buffer 5120 bytes (was 512); "n" = frames in the message, "more" = frames left out (0 normally).
*   - CANST line: id400/id401/id163/other replaced by ids= (different IDs seen), sample= (IDs in this sample),
*     full= (frames of IDs that did not fit in the table), mbs= (working mailboxes).
*
* v13.6: main() calls sd_port_spi_init() after the LPSPI2 init (sd_port.c now uses LPSPI2 + CS PTA15).
*
* v13.5: IMU published as its own JSON on MQTT_IMU_TOPIC (ADHR/vehicles/EV-001/imu) every ~5 s,
*   with or without a GNSS fix. Console: "IMUJSON {...}" + "PUBIMU poll=.. res=0/1". The telemetry JSON,
*   the CAN publish and LOG.CSV are unchanged (the IMU fields also stay in the telemetry JSON).
*
* v13.4 debug: g_mqtt_fail_step (which connect step failed), g_mqtt_connect_code (+CMQTTCONNECT code),
*   g_mqtt_reply (module's raw reply of the failed step) - for the Expressions tab. No logic change.
*
* v13.3 fix: a successful CAN publish now resets g_mqtt_fail_streak. Before, without a GNSS fix (no GNSS
*   publish to reset it), every 3rd CAN publish failure over the whole run counted as "3 in a row",
*   so MQTT was torn down and reconnected for no reason (and then hit the client-acquire ERROR).
*
* v13.2 fix: when AT+CMQTTACCQ answers ERROR (client 0 still held by the SIM7600 from the previous
*   run), the client is released with longer waits, MQTT is restarted and the acquire is tried once more.
*
* v13.1 changes (CAN to the cloud, nothing else changed - new lines marked "v13.1"):
*   - every 5 s CAN sample (the same frames written to CAN.CSV) is also published as one JSON
*     on MQTT_CAN_TOPIC (default ADHR/vehicles/EV-001/can), whether or not GNSS has a fix:
*
{"dev":"EV-001","type":"can","poll":..,"time_ms":..,"utc":"..","frames": [{"ts_ms":..,"id":"400","dlc":8,"data":"3C 00 .."}]}
*   - console: "CANJSON {...}" before sending, "PUBCAN poll=.. res=0/1" after (dashboard reads both).
*   - the publish runs in mqtt_service() (main loop), never inside the IMU window or an MQTT wait.
*
* v13 changes (CAN logger added, nothing else changed - every new line is marked "v13"):
*   - FlexCAN0 (board J21 CAN0 PHY), the CAN logger main.c logic unchanged: mailboxes 0..3 polled,
*     the latest frame of each tracked ID (0x400, 0x401, 0x163) kept in a slot, and every
*     STORE_PERIOD_MS (5 s, g_msTick from your SysTick_Setup_1ms) up to 3 lines are written.
*   - the CAN lines go to CAN.CSV ("time_ms,id_hex,dlc,data") on the SAME card as LOG.CSV
*     (the card is mounted by the LOG.CSV code on LPSPI2; the CAN main's own SD on LPSPI1,
*     sd_port_spi_init() and sd_init() are NOT used, because LPSPI1 is the IMU now).
*   - can_tlm.c (Tlm_*) is NOT used (it would fight LPUART3 with this console). Instead the
*     console gets "CANROW time_ms,id,dlc,data" per stored line and one
"CANST ..." line per 5 s.
*   - CAN mailboxes are also read during the ~1 s IMU window and every ~1 ms inside MQTT waits,
*     so frames keep being collected while the SIM7600 is busy. No SD write happens inside an
*     MQTT wait (the 5 s store runs right after it).
*   - CAN.CSV failure never stops GNSS / IMU / MQTT / LOG.CSV: it is reopened every 2 s.
*
* v12 changes (SD card added, nothing else changed):
*   - LOG.CSV on the SD card (FatFs + your diskio.c), SD on LPSPI2:
*       CS = PTA15, SCK = PTB29, SIN (MISO) = PTB2, SOUT (MOSI) = PTB3 (set in the Pins / Peripherals tools).
*   - one row every MQTT_PUBLISH_PERIOD_S polls (~5 s), with or without fix / network / MQTT.
*     Columns = the keys of the MQTT JSON, in the same order, built from the same values:
*
dev,poll,fix,utc,ist,lat,lon,alt_m,speed_kmh,course_deg,hdop,upd,last_update,
*       imu_ok,imu_seq,ax_mg,ay_mg,az_mg,gx_mdps,gy_mdps,gz_mdps,imu_status
*   - header written once when the file is new, rows appended, f_sync after every row.
*   - console: "# SD LOG.CSV open" / "# SD LOG.CSV not open ..." and one
"CSV ..." line per row.
*   - an SD failure never stops GNSS / IMU / MQTT: the card is retried every SD_RETRY_POLLS polls.
*
* v11.2 changes (keep-alive during MQTT waits):
*   - while an MQTT command waits for the module (wait_tag(), up to 15 s / 30 s), the board no longer
*     goes silent: the IMU is still read every ~5 ms (with the "IMU,..." frame every 10 samples),
*     and the GNSS line + IMU line are printed every ~1 s, exactly as in the main loop.
*   - while a console line is printed in that wait, con_putc() keeps reading the module's UART,
*     so no MQTT reply bytes are lost. No IMU read within ~20 ms of a received reply byte.
*   - nothing else changed: same timeouts, same MQTT logic, same GNSS / IMU code.
*
* v11.1 changes (GNSS only):
*   - stage 9 no longer stops GNSS forever: AT is retried once per poll, GNSS starts when the module answers,
*     and a "GNSS ... fix=0 stage=9" line is printed every poll meanwhile.
*   - MQTT_REG_TRIES 20 -> 1: with a SIM but no network the firmware no longer waits ~20 s for
*     registration every 20 polls, so GNSS lines keep coming about once per second.
*
* v11 changes:
*   - SD card / FatFs / CSV log removed.
*   - the old LPSPI0 IMU code (v9/v10) removed, replaced by the IMU main.c (LPSPI1):
*       spi_xfer(), imu_read(), imu_write(), to_i16(), capture_diag(), delay() copied as-is,
*       the IMU main() split into imu_setup() (steps 1-3) and imu_poll() (step 4 loop body).
*       Only difference: where the IMU main() stopped with for(;;){} on an error, imu_setup()
*       returns 0 instead, so GNSS/MQTT keep running without the IMU.
*   - the IMU is polled during the ~1 s pause at the end of every GNSS poll, with the same
*     delay(20000u) between reads as the IMU main.c.
*   - console (LPUART3): "IMU seq=.. ok=.. status=.. ax=.. ..." once per poll, and
*     "IMU,seq,ax,ay,az,gx,gy,gz,status,0,0,0" every 10 samples (same formats as v10).
*     ax..az in mg (raw x 0.061), gx..gz in mdps (raw x 8.75); the raw values stay in g_accel / g_gyro.
*   - the MQTT JSON keeps the same IMU keys (imu_ok, imu_seq, ax_mg ... gz_mdps, imu_status).
*   - g_status (IMU): 0 = OK, 1 = SPI error, 2 = WHO_AM_I mismatch (from the IMU main.c).
*
* v8 changes (only the MQTT part, GNSS is untouched):
*   - topic / client id / APN now match the rest of the pipeline (Aaryan's bridge, logger, dashboard)
*   - JSON keys renamed to what cloud_logger.py and pipeline_dashboard.py read: *       dev, poll, fix, utc, ist, lat, lon, alt_m, speed_kmh, course_deg, hdop, upd, last_update
*   - console prints NET / JSON / PUB / MQTT lines in the format pipeline_dashboard.py parses
*   - AT+CGPADDR=1 is read, so the dashboard can show the mobile-data IP
*   - "+CMQTTSTART: 23" (already started) is accepted as success
*   - when an MQTT step fails, the module's raw reply is printed as "#
reply: ..."
*   MCU TX = PTC15 (J12-15) -> module RXD,  MCU RX = PTC16 (J12-13) <- module TXD
*   Console: LPUART3 TX -> USB-TTL RX -> laptop (gnss_viewer.py or any terminal), 115200 8N1
*
* New in v6 (everything from v5 is unchanged):
*   - every MQTT_PUBLISH_PERIOD_S seconds (5 s) all the data is published as one JSON line:
*
{"id":"dev01","utc":"2026-12-02T05:23:41Z","ist":"2026-12-02T10:53:41+05:30",
*
"lat":12.971600,"lon":77.594600,"alt":920.0,"spd":0.0,"hdop":0.8,"fix":1,
*        "upd":0,"polls":123}
*       spd = km/h, hdop = 1 decimal, ist = UTC + 5:30 (date rolls over correctly),
*       upd = polls since the last valid fix (0 = fresh fix, about 1 s per poll),
*       polls = poll counter since start-up
*     The 5 s period is measured with the GNSS UTC clock while there is a fix (so it does not
*     drift with the AT command timing), and with the poll counter while there is none.
*   - uses the SIM7600 built-in MQTT client (AT+CMQTT...), no TCP/IP stack needed on the MCU:
*       check SIM (AT+CPIN?) -> wait for network registration -> set APN ->
*       AT+CMQTTSTART -> AT+CMQTTACCQ -> AT+CMQTTCONNECT
*       publish: AT+CMQTTTOPIC, AT+CMQTTPAYLOAD, AT+CMQTTPUB
*   - if a publish fails MQTT_FAIL_LIMIT times in a row, the client is torn down and
*     reconnected (retry every MQTT_RETRY_POLLS polls); GNSS polling keeps running meanwhile
*   - console: "# PUB {json}" for every publish, "# MQTT ..." status lines
*   - EDIT the settings in the "MQTT settings" block below (APN, broker, topic, client id)
*
* GNSS part (same as v5):
*   - AT until OK, ATE0, constellations, AT+CGPS=1,1, AT+CGPSINFO + AT+CGNSSINFO every ~1 s,
*     one "GNSS poll=.. fix=.. ..." line per poll on the console
*/
#include <stdint.h>
#include "Mcal.h"
#include "Clock_Ip.h"
#include "Clock_Ip_Cfg.h"
#include "OsIf.h"
#include "Siul2_Port_Ip.h"
#include "Siul2_Port_Ip_Cfg.h"
#include "Lpspi_Ip.h"
#include "Lpspi_Ip_Sa_PBcfg.h"
#include "Lpuart_Uart_Ip.h"
#include "Lpuart_Uart_Ip_Types.h"
typedef sint32 int32;   /* the RTD names the signed 32-bit type sint32 */
/* ---- CAN logger (v13) ---- */
#define CAN_ENABLE               1u    /* 0 = no CAN at all, exactly like v12 */
#define CAN_INTCTRL_INIT         0u    /* 1 = call IntCtrl_Ip_Init(&IntCtrlConfig_0) like the CAN main.c.
                                        * Only needed for CAN_USE_POLLING 0 (interrupt mode) and only if the
                                        * IntCtrl_Ip component is in this project's config */
#if (CAN_ENABLE != 0u)
#include "Flexcan_Ip.h"
#if (CAN_INTCTRL_INIT != 0u)
#include "IntCtrl_Ip.h"
#include "IntCtrl_Ip_Cfg.h"
#endif
#endif
#define UART_INSTANCE     2u
#define REPLY_MAX         256u
#define LINE_MAX          128u
#define AT_RETRIES        20u
#define AT_RETRIES_RESET  60u          /* after AT+CRESET the module needs longer to boot */
#define RX_FIRST_WAIT     2000000u
#define RX_QUIET          400000u
#define TX_GUARD          2000000u
#define DELAY_500MS       12000000u
#define DELAY_1S          24000000u
/* ---- GNSS settings ---- */
#define GNSS_SET_MODE        1u        /* 1 = make the module use GNSS_MODE_WANTED, 0 = only read it */
#define GNSS_MODE_WANTED     15u       /* bit0 GLONASS, bit1 BeiDou, bit2 Galileo, bit3 QZSS (GPS always on) */
#define GNSS_DPO_WANTED      0u        /* keep DPO off */
#define GNSS_MODE_CMD        "AT+CGNSSMODE=15,0\r"   /* keep this matching the two values above */
#define GNSS_RECHECK_POLLS   30u
#define GNSS_MIN_SATS_2D     3u        /* minimum for any fix (2D) */
#define GNSS_MIN_SATS_3D     4u        /* minimum for a 3D fix (x, y, z + clock) */
#define GNSS_GOOD_SATS       6u        /* "good" fix: 3D, this many satellites or more ... */
#define GNSS_GOOD_HDOP_X10   20        /* ... and HDOP below 2.0 */
#define CGNSSINFO_FIELDS     16u       /* field count in the SIMCom AT manual */
/* ---- MQTT settings (EDIT THESE) ---- */
#define MQTT_ENABLE              1u    /* 0 = GNSS only, exactly like v5 */
#define MQTT_APN                 "airtelgprs.com"            /* your operator's APN (Airtel: airtelgprs.com, Jio: jionet, Vi: www) */
#define MQTT_BROKER_URL          "tcp://adhr-fleet.duckdns.org:1883"  /* permanent DNS pointing to your EC2 broker */
#define MQTT_CLIENT_ID           "ADHR-EV-001"               /* must be unique on the broker */
#define MQTT_USERPASS            ""                          /* or ",\"user\", \"password\"" (with the leading comma) */
#define MQTT_TOPIC               "ADHR/vehicles/EV-001/telemetry"    /* MUST match vision-backend */
#define MQTT_DEVICE_ID           "EV-001"                    /* Vehicle_ID sent in JSON */
#define MQTT_QOS                 "1"                         /* "0", "1" or "2" */
#define MQTT_PUBLISH_PERIOD_S    5u    /* publish every 5 seconds */
#define MQTT_PUBLISH_WITHOUT_FIX 0u    /* 1 = also publish when there is no fix (fix:0, old values) */
#define MQTT_RETRY_POLLS         20u   /* wait this many polls between connect attempts */
#define MQTT_FAIL_LIMIT          3u    /* consecutive publish failures before reconnecting */
#define MQTT_REG_TRIES           1u    /* v11.1: was 20 (~20 s wait). 1 = check once, GNSS polling is not held up when there is no network */
#define MQTT_JSON_MAX            512u  /* v9: was 384; the JSON is about 240 characters + about 130 for the IMU fields */
#define MQTT_NET_REPORT_POLLS    30u   /* refresh signal / IP and print a NET line this often */
#define MQTT_CAN_ENABLE          1u    /* v13.1: 1 = publish every 5 s CAN sample as its own JSON */
#define MQTT_CAN_TOPIC           "ADHR/vehicles/EV-001/can"  /* v13.1: CAN topic (kept off the telemetry topic,
                                                             * so vision-backend only gets the GNSS/IMU JSON) */
#define MQTT_IMU_ENABLE          1u    /* v13.5: 1 = publish the IMU as its own JSON every MQTT_PUBLISH_PERIOD_S polls */
#define MQTT_IMU_TOPIC           "ADHR/vehicles/EV-001/imu"  /* v13.5: IMU topic (separate from GNSS telemetry and CAN) */
/* ---- SD card CSV log (v12) ---- */
#define SD_LOG_ENABLE            1u    /* 1 = write LOG.CSV on the SD card (needs ff.c + ffconf.h + your diskio.c in the build) */
#define SD_SPI_INIT_IN_MAIN      1u    /* 1 = main() calls Lpspi_Ip_Init() for the SD unit. 0 if your diskio.c already does it */
/* LPSPI2 unit generated by the Peripherals tool: copy the exact "Lpspi_Ip_PhyUnitConfig_..._Instance_2"
* name from generate/include/Lpspi_Ip_Sa_PBcfg.h here (the IMU one ends in _Instance_1) */
#define SD_SPI_PHY_CONFIG        (&Lpspi_Ip_PhyUnitConfig_SpiPhyUnit_1_Instance_2)
#define SD_LOG_FILE              "LOG.CSV"   /* one file, rows appended, header written once when the file is new */
#define SD_LOG_PERIOD_POLLS      MQTT_PUBLISH_PERIOD_S   /* one row every 5 polls (~5 s), same period as the MQTT publish */
#define SD_RETRY_POLLS           10u   /* after an SD error, mount / open again this many polls later */
#define CSV_ROW_MAX              512u
#if (SD_LOG_ENABLE != 0u)
extern void sd_port_spi_init(void);    /* v13.6: from sd_port.c (LPSPI2 + CS PTA15) */
#endif
/* ---- CAN settings (v13, copied from the CAN logger main.c; v14: every ID of the vehicle) ---- */
/* ---------------- ADJUST: names from your generated config ---------------- */
#define CAN_INSTANCE        0U
#define NUM_RX_MB           16U         /* v14: was 4. RX mailboxes 0..15, every one accepts all IDs.
                                        * More mailboxes = more frames buffered between two polls (a vehicle
                                        * bus sends hundreds to thousands of frames per second). Must not be more
                                        * than the message buffers enabled in FlexCAN_Config0 (Peripherals tool,
                                        * FlexCAN component). Check "# CAN ... mbs=16/16" on the console. Max 32 */
#define CAN_EXT_RX_MB       4U          /* v14: the LAST 4 of those mailboxes (12..15) receive 29-bit (extended)
                                        * IDs, mailboxes 0..11 receive 11-bit IDs. Most cars use 11-bit IDs;
                                        * trucks / buses (J1939) use 29-bit: then set this to 12. 0 = 11-bit only */
#define CAN_USE_POLLING     1           /* 1 = poll mailboxes in main loop, 0 = interrupt mode */
#define CAN_CTRL_CONFIG     FlexCAN_Config0
/* -------------------------------------------------------------------------- */
#define MAX_CAN_IDS         48U         /* v14: different CAN IDs kept (was 3 fixed IDs). Max 254.
                                        * IDs beyond this are counted in g_canIdsFull, not stored */
#define STORE_PERIOD_MS     5000U       /* STORE: write the samples to the SD card every 5 seconds */
#define RETRY_PERIOD_MS     2000U       /* CAN.CSV reopen period after an error */
#define LINE_MAX_LEN        64U         /* max bytes of one CAN CSV line (real max is ~45) */
#define CAN_LOG_FILE        "CAN.CSV"   /* v13: separate file, LOG.CSV columns stay exactly as in v12 */
#define CAN_CONSOLE_ROWS    1U          /* v14: 1 = one "CANROW" line per ID every 5 s on the console.
                                        * 0 = only the CANST line (use 0 if the console gets too busy: the
                                        * dashboard still gets every ID from the CANJSON line and the cloud) */
#define CAN_JSON_MAX        5120U       /* v14: CAN JSON buffer (was MQTT_JSON_MAX = 512, room for ~5 frames).
                                        * About 95 bytes per ID; the SIM7600 takes payloads up to 10240 bytes */
/* =========================================================
* IMU (from the IMU main.c, unchanged)
* ========================================================= */
/* ---------------------------- EDIT HERE ---------------------------- */
/* LPSPI instance that PTB14..PTB17 belong to: LPSPI1 (from the Pins tool). */
#define IMU_SPI_INSTANCE     1u
/* Names generated by the Peripherals tool for the Lpspi component.
* PHY_CONFIG was read from your generated Lpspi_Ip_Sa_PBcfg.c.
* DEVICE follows the same naming pattern but has NOT been checked: search
* the generated file for "Lpspi_Ip_DeviceAttributes" and correct it if it
* differs.                                                             */
#define IMU_SPI_PHY_CONFIG   (&Lpspi_Ip_PhyUnitConfig_SpiPhyUnit_0_Instance_1)
#define IMU_SPI_DEVICE (&Lpspi_Ip_DeviceAttributes_SpiExternalDevice_0_Instance_1)
/* Names generated by the Port (Siul2) component.                       */
#define PORT_PIN_COUNT NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals
#define PORT_PIN_CONFIG g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals
/* ------------------------------------------------------------------- */
/* ASM330LHH registers (check against the datasheet) */
#define REG_WHO_AM_I         0x0Fu
#define REG_CTRL1_XL         0x10u
#define REG_CTRL2_G          0x11u
#define REG_CTRL3_C          0x12u
#define REG_STATUS           0x1Eu
#define REG_OUTX_L_G         0x22u   /* gyro X,Y,Z then accel X,Y,Z (12 bytes) */
#define WHO_AM_I_EXPECTED    0x6Bu   /* confirm in the datasheet */
#define SPI_READ_BIT         0x80u
#define SPI_TIMEOUT          10000u
volatile uint8_t  g_status  = 0u;
volatile uint8_t  g_who_am_i = 0u;
volatile int16_t  g_accel[3];
volatile int16_t  g_gyro[3];
volatile uint32_t g_samples = 0u;
/* Register snapshot of the LPSPI instance, taken when a transfer fails.
* Add these in the Expressions tab and send a screenshot.             */
volatile uint32_t g_frame_before = 0xFFFFu; /* FrameSize from the generated config */
volatile uint32_t g_frame_ret    = 0xFFu;   /* result of Lpspi_Ip_UpdateFrameSize  */
volatile uint32_t g_dbg_hwstatus = 0xFFu;   /* Lpspi_Ip_GetStatus: 0 uninit, 1 idle, 2 busy, 3 fault */
volatile uint32_t g_dbg_cr       = 0u;
volatile uint32_t g_dbg_sr       = 0u;
volatile uint32_t g_dbg_fsr      = 0u;
volatile uint32_t g_dbg_tcr      = 0u;
volatile uint32_t g_dbg_ccr      = 0u;
volatile uint32_t g_dbg_cfgr1    = 0u;
static LPSPI_Type * const dbg_bases[LPSPI_INSTANCE_COUNT] = IP_LPSPI_BASE_PTRS;
static void capture_diag(void)
{
    LPSPI_Type *b = dbg_bases[IMU_SPI_INSTANCE];
    g_dbg_hwstatus = (uint32_t)Lpspi_Ip_GetStatus(IMU_SPI_INSTANCE);
    g_dbg_cr    = b->CR;
    g_dbg_sr    = b->SR;
    g_dbg_fsr   = b->FSR;
    g_dbg_tcr   = b->TCR;
    g_dbg_ccr   = b->CCR;
    g_dbg_cfgr1 = b->CFGR1;
}
/* Diagnostics: raw return codes of the driver calls (0xFF = not called yet).
* LPSPI_IP_STATUS_SUCCESS is 0. See Lpspi_Ip_Types.h for the other values. */
volatile uint32_t g_init_ret = 0xFFu;   /* Lpspi_Ip_Init                    */
volatile uint32_t g_mode_ret = 0xFFu;   /* Lpspi_Ip_UpdateTransferMode      */
volatile uint32_t g_spi_ret  = 0xFFu;   /* last Lpspi_Ip_SyncTransmit       */
/* ---- merge (v11) ---- */
volatile uint32 g_imu_ok;              /* 1 = imu_setup() passed, the IMU is polled; 0 = IMU skipped */
#define IMU_LOOPS_PER_POLL     1000u   /* imu_poll() + delay(20000u) this many times = the ~1 s pause per GNSS poll */
#define TELEMETRY_SAMPLE_DIVIDER 10u   /* "IMU,..." frame every 10 samples (104 Hz / 10 = ~10 frames/s) */
/* wait loops: delay_loop(WAIT_STEP) is about 20 us, so LOOPS_PER_MS steps are about 1 ms.
* Each step also polls the UART, so no bytes are lost while waiting. */
#define WAIT_STEP         480u
#define LOOPS_PER_MS      50u
#define LPUART2_BASE      0x40330000u
#define LPUART2_STAT      (*(volatile uint32 *)(LPUART2_BASE + 0x14u))
#define LPUART2_CTRL      (*(volatile uint32 *)(LPUART2_BASE + 0x18u))
#define LPUART2_DATA      (*(volatile uint32 *)(LPUART2_BASE + 0x1Cu))
/* Console UART. 0x40334000 is LPUART3 on S32K3; you can check it against IP_LPUART_3_BASE
* in the RTD header S32K312_LPUART.h */
#define CONSOLE_INSTANCE  3u
#define LPUART3_BASE      0x40334000u
#define LPUART3_STAT      (*(volatile uint32 *)(LPUART3_BASE + 0x14u))
#define LPUART3_CTRL      (*(volatile uint32 *)(LPUART3_BASE + 0x18u))
#define LPUART3_DATA      (*(volatile uint32 *)(LPUART3_BASE + 0x1Cu))
#define STAT_PF           (1u << 16)
#define STAT_FE           (1u << 17)
#define STAT_NF           (1u << 18)
#define STAT_OR           (1u << 19)
#define STAT_RDRF         (1u << 21)
#define STAT_TC           (1u << 22)
#define STAT_TDRE         (1u << 23)
#define CTRL_RE           (1u << 18)
#define CTRL_TE           (1u << 19)
/* ---- watch these (same as v3) ---- */
volatile uint32 g_uart_stage;      /* 0 start, 1 init, 2 module OK, 3 polling, 4 changing constellations, 9 failed */
volatile uint32 g_uart_ok_found;
volatile uint32 g_poll_count;
volatile uint32 g_gnss_starts;     /* times the firmware started the receiver (answered OK) */
volatile uint32 g_gnss_fix;        /* 1 = valid position in the last +CGPSINFO reply */
volatile uint32 g_gnss_updates;    /* number of valid fixes parsed */
volatile int32  g_lat_e7;          /* latitude  in degrees x 1e7, south negative */
volatile int32  g_lon_e7;          /* longitude in degrees x 1e7, west negative */
volatile int32  g_alt_dm;          /* altitude in decimetres */
volatile int32  g_speed_x100;      /* speed x100 in knots (SIMCom AT manual) */
volatile int32  g_course_x100;     /* course x100 degrees */
volatile uint32 g_date_ddmmyy;     /* UTC date */
volatile uint32 g_time_hhmmss;     /* UTC time */
volatile uint32 g_rx_or_count;
volatile uint32 g_rx_fe_count;
volatile uint32 g_rx_nf_count;
volatile char   g_cgpsinfo[REPLY_MAX];
/* ---- v4 ---- */
volatile int32  g_speed_kmh_x100;  /* speed x100 in km/h */
volatile uint32 g_gnss_start_errors;   /* AT+CGPS=1,1 did not answer OK */
/* constellations */
volatile uint32 g_cnss_mode_valid;     /* 1 = AT+CGNSSMODE? was read */
volatile uint32 g_cnss_mode;           /* bitmask the module reports */
volatile uint32 g_cnss_dpo;            /* DPO setting the module reports */
volatile uint32 g_cnss_glonass;        /* 1 = enabled (decoded from g_cnss_mode) */
volatile uint32 g_cnss_beidou;
volatile uint32 g_cnss_galileo;
volatile uint32 g_cnss_qzss;
volatile uint32 g_cnss_mode_ok;        /* 1 = module uses GNSS_MODE_WANTED */
volatile uint32 g_cnss_mode_set_errors;
volatile uint32 g_module_resets;       /* AT+CRESET sent by the firmware */
volatile char   g_cgnssmode[REPLY_MAX];
/* fix quality from AT+CGNSSINFO */
volatile uint32 g_cgnss_fields;        /* fields counted in the last +CGNSSINFO line */
volatile uint32 g_cgnss_format_ok;     /* 1 = 16 fields as in the manual */
volatile uint32 g_cgnss_updates;       /* +CGNSSINFO replies that had a fix */
volatile uint32 g_fix_mode;            /* 0 = none, 2 = 2D, 3 = 3D */
volatile uint32 g_sats_gps;            /* satellites used, per system */
volatile uint32 g_sats_glonass;
volatile uint32 g_sats_beidou;
volatile uint32 g_sats_used;           /* GPS + GLONASS + BeiDou (Galileo/QZSS are not listed by +CGNSSINFO) */
volatile uint32 g_sats_used_min;       /* lowest count seen while fixed (0 until the first fix) */
volatile uint32 g_sats_used_max;       /* highest count seen while fixed */
volatile int32  g_pdop_x10;
volatile int32  g_hdop_x10;
volatile int32  g_vdop_x10;
volatile uint32 g_fix_2d_ok;           /* 1 = fix with at least GNSS_MIN_SATS_2D satellites */
volatile uint32 g_fix_3d_ok;           /* 1 = 3D fix with at least GNSS_MIN_SATS_3D satellites */
volatile uint32 g_fix_good;            /* 1 = 3D, >= GNSS_GOOD_SATS satellites, HDOP < 2.0 */
volatile char   g_cgnssinfo[REPLY_MAX];
/* ---- new in v6: SIM / network / MQTT status (watch these) ---- */
volatile uint32 g_sim_ready;           /* 1 = AT+CPIN? says READY */
volatile uint32 g_net_reg;             /* 1 = registered on the network */
volatile uint32 g_csq;                 /* signal quality 0..31 (99 = unknown) */
volatile uint32 g_mqtt_state;          /* 0 idle/down, 1 waiting for network, 2 connecting, 3 connected */
volatile uint32 g_mqtt_connects;       /* successful broker connections */
volatile uint32 g_mqtt_connect_errors;
volatile uint32 g_mqtt_pubs;           /* successful publishes */
volatile uint32 g_mqtt_pub_errors;
volatile uint32 g_mqtt_fail_streak;
volatile uint32 g_mqtt_next_try;       /* poll number of the next connect attempt */
char            g_payload[MQTT_JSON_MAX];   /* last JSON built */
volatile uint32 g_last_fix_poll;       /* poll number of the last valid fix */
volatile uint32 g_last_pub_poll;       /* poll number of the last publish attempt */
volatile uint32 g_last_pub_sod;        /* GNSS seconds-of-day of the last publish made with a fix */
volatile uint32 g_pub_have_sod;        /* 1 = g_last_pub_sod is valid */
/* ---- new in v8 ---- */
volatile uint32 g_pdp_ok;              /* 1 = AT+CGPADDR=1 gave a real IP address */
char            g_ip[24];              /* mobile-data IP as text */
volatile uint32 g_mqtt_lost;           /* times the connection was torn down after failed publishes */
volatile uint32 g_mqtt_last_res;       /* 0 = last publish OK, 1 = failed */
/* ---- v13.4: which MQTT connect step failed (watch these in Expressions) ---- */
volatile uint32 g_mqtt_fail_step;      /* 0 = connected / none, 1 = SIM (AT+CPIN?), 2 = network registration,
                                        * 3 = AT+CMQTTSTART, 4 = AT+CMQTTACCQ (client), 5 = AT+CMQTTCONNECT (broker) */
volatile uint32 g_mqtt_connect_code = 0xFFu;  /* XX from "+CMQTTCONNECT: 0,XX" (0 = OK, 0xFF = no answer) */
volatile char   g_mqtt_reply[REPLY_MAX];      /* module's raw reply of the step that failed */
/* ---- new in v12: SD card (watch these) ---- */
volatile uint32 g_sd_spi_ret = 0xFFu;  /* Lpspi_Ip_Init for the SD unit (0 = OK, 0xFF = not called) */
volatile uint32 g_log_rows;            /* CSV rows built */
volatile uint32 g_sd_ok;               /* 1 = card mounted and LOG.CSV open */
volatile uint32 g_sd_rows;             /* rows written to the card */
volatile uint32 g_sd_errors;
volatile uint32 g_sd_last_fr;          /* last FatFs result code (0 = FR_OK, see ff.h FRESULT) */
volatile uint32 g_sd_next_try;         /* poll number of the next mount / open attempt */
char            g_csv[CSV_ROW_MAX];    /* last CSV row built */
/* ---------------- small string builder ---------------- */
typedef struct
{
    char  *b;
    uint32 n;
    uint32 max;
} sb_t;
static void sb_init(sb_t *s, char *buf, uint32 max)
{
    s->b = buf;
    s->n = 0u;
    s->max = max;
    buf[0] = '\0';
}
static void sb_putc(sb_t *s, char c)
{
    if ((s->n + 1u) < s->max)
    {
        s->b[s->n] = c;
        s->n++;
        s->b[s->n] = '\0';
    }
}
static void sb_str(sb_t *s, const char *t)
{
    while (*t != '\0')
    {
        sb_putc(s, *t);
        t++;
    }
}
/* unsigned number, padded with leading zeros to at least 'width' digits */
static void sb_u32w(sb_t *s, uint32 v, uint32 width)
{
    char b[11];
    uint32 i = 0u;
    do
    {
        b[i] = (char)('0' + (v % 10u));
        i++;
        v /= 10u;
    } while (v != 0u);
    while (i < width)
    {
        b[i] = '0';
        i++;
    }
    while (i > 0u)
    {
        i--;
        sb_putc(s, b[i]);
    }
}
/* prints v / scale with all its decimals: sb_fixed(s, 12971600, 1000000u) -> 12.971600 */
static void sb_fixed(sb_t *s, int32 v, uint32 scale)
{
    uint32 a;
    uint32 div;
    if (v < 0)
    {
        sb_putc(s, '-');
        a = (uint32)(-v);
    }
    else
    {
        a = (uint32)v;
    }
    sb_u32w(s, a / scale, 1u);
    sb_putc(s, '.');
    for (div = scale / 10u; div > 0u; div /= 10u)
    {
        sb_putc(s, (char)('0' + ((a / div) % 10u)));
    }
}
/* ---------------- console (LPUART3, transmit only) ---------------- */
/* v11.2: set only while wait_tag() prints keep-alive lines: con_putc() then keeps
* reading the module's UART into this buffer, so no reply bytes are lost */
static uint8  *g_ka_rx = (uint8 *)0;
static uint32 *g_ka_n  = (uint32 *)0;
static uint32 rx_service(uint8 *buf, uint32 *n, uint32 max);
static void con_putc(char c)
{
    uint32 guard = 0u;
    while (((LPUART3_STAT & STAT_TDRE) == 0u) && (guard < TX_GUARD))
    {
        if (g_ka_rx != (uint8 *)0)
        {
            (void)rx_service(g_ka_rx, g_ka_n, REPLY_MAX);
        }
        guard++;
    }
    LPUART3_DATA = (uint32)(uint8)c;
}
static void con_str(const char *s)
{
    while (*s != '\0')
    {
        con_putc(*s);
        s++;
    }
}
/* unsigned number, padded with leading zeros to at least 'width' digits */
static void con_u32w(uint32 v, uint32 width)
{
    char b[11];
    uint32 i = 0u;
    do
    {
        b[i] = (char)('0' + (v % 10u));
        i++;
        v /= 10u;
    } while (v != 0u);
    while (i < width)
    {
        b[i] = '0';
        i++;
    }
    while (i > 0u)
    {
        i--;
        con_putc(b[i]);
    }
}
static void con_u32(uint32 v)
{
    con_u32w(v, 1u);
}
/* prints v / scale with all its decimals: con_fixed(129715987, 10000000u) -> 12.9715987 */
static void con_fixed(int32 v, uint32 scale)
{
    uint32 a;
    uint32 div;
    if (v < 0)
    {
        con_putc('-');
        a = (uint32)(-v);
    }
    else
    {
        a = (uint32)v;
    }
    con_u32(a / scale);
    con_putc('.');
    for (div = scale / 10u; div > 0u; div /= 10u)
    {
        con_putc((char)('0' + ((a / div) % 10u)));
    }
}
static void con_kv_u32(const char *key, uint32 v)
{
    con_putc(' ');
    con_str(key);
    con_putc('=');
    con_u32(v);
}
static void con_kv_fixed(const char *key, int32 v, uint32 scale)
{
    con_putc(' ');
    con_str(key);
    con_putc('=');
    con_fixed(v, scale);
}
/* one data line per poll; the viewer reads lines that start with "GNSS" */
static void con_report(void)
{
    con_str("GNSS");
    con_kv_u32("poll", g_poll_count);
    con_kv_u32("fix", g_gnss_fix);
    con_kv_u32("mode", g_fix_mode);
    con_kv_u32("sats", g_sats_used);
    con_kv_u32("gps", g_sats_gps);
    con_kv_u32("glo", g_sats_glonass);
    con_kv_u32("bds", g_sats_beidou);
    if (g_gnss_fix != 0u)
    {
        con_kv_fixed("lat", g_lat_e7, 10000000u);
        con_kv_fixed("lon", g_lon_e7, 10000000u);
        con_kv_fixed("alt", g_alt_dm, 10u);
        con_kv_fixed("kn", g_speed_x100, 100u);
        con_kv_fixed("kmh", g_speed_kmh_x100, 100u);
        con_kv_fixed("crs", g_course_x100, 100u);
        con_str(" date=");
        con_u32w(g_date_ddmmyy, 6u);
        con_str(" time=");
        con_u32w(g_time_hhmmss, 6u);
    }
    if (g_fix_mode != 0u)
    {
        con_kv_fixed("pdop", g_pdop_x10, 10u);
        con_kv_fixed("hdop", g_hdop_x10, 10u);
        con_kv_fixed("vdop", g_vdop_x10, 10u);
    }
    con_kv_u32("good", g_fix_good);
    if (g_cnss_mode_valid != 0u)
    {
        con_kv_u32("cmode", g_cnss_mode);
    }
    con_kv_u32("stage", g_uart_stage);
    con_kv_u32("starts", g_gnss_starts);
    con_str("\r\n");
}
static void con_status(const char *msg)
{
    con_str("# ");
    con_str(msg);
    con_str("\r\n");
}
static void delay_loop(uint32 n)
{
    volatile uint32 i;
    for (i = 0u; i < n; i++)
    {
    }
}
static uint32 rx_service(uint8 *buf, uint32 *n, uint32 max)
{
    uint32 got = 0u;
    uint32 st = LPUART2_STAT;
    uint32 err = st & (STAT_OR | STAT_FE | STAT_NF | STAT_PF);
    if (err != 0u)
    {
        if ((err & STAT_OR) != 0u) { g_rx_or_count++; }
        if ((err & STAT_FE) != 0u) { g_rx_fe_count++; }
        if ((err & STAT_NF) != 0u) { g_rx_nf_count++; }
        LPUART2_STAT = err;
    }
    while ((LPUART2_STAT & STAT_RDRF) != 0u)
    {
        uint8 c = (uint8)LPUART2_DATA;
        if (*n < (max - 1u))
        {
            buf[*n] = c;
            (*n)++;
        }
        got++;
    }
    return got;
}
static void tx_byte(uint8 c, uint8 *rxbuf, uint32 *rxn)
{
    uint32 guard = 0u;
    while (((LPUART2_STAT & STAT_TDRE) == 0u) && (guard < TX_GUARD))
    {
        (void)rx_service(rxbuf, rxn, REPLY_MAX);
        guard++;
    }
    LPUART2_DATA = (uint32)c;
}
static void tx_str(const char *s, uint8 *rxbuf, uint32 *rxn)
{
    uint32 guard = 0u;
    while (*s != '\0')
    {
        tx_byte((uint8)*s, rxbuf, rxn);
        s++;
    }
    while (((LPUART2_STAT & STAT_TC) == 0u) && (guard < TX_GUARD))
    {
        (void)rx_service(rxbuf, rxn, REPLY_MAX);
        guard++;
    }
}
static void collect_reply(uint8 *buf, uint32 *n)
{
    uint32 idle = 0u;
    for (;;)
    {
        if (rx_service(buf, n, REPLY_MAX) != 0u)
        {
            idle = 0u;
        }
        else
        {
            idle++;
            if (idle > ((*n == 0u) ? RX_FIRST_WAIT : RX_QUIET))
            {
                break;
            }
        }
    }
}
static uint32 do_cmd(const char *cmd, uint8 *rx)
{
    uint32 n = 0u;
    (void)rx_service(rx, &n, REPLY_MAX);
    n = 0u;
    tx_str(cmd, rx, &n);
    collect_reply(rx, &n);
    rx[n] = 0u;
    return n;
}
static void publish(volatile char *dst, const uint8 *src, uint32 n)
{
    uint32 i;
    for (i = 0u; (i < n) && (i < (REPLY_MAX - 1u)); i++)
    {
        dst[i] = (char)src[i];
    }
    dst[i] = '\0';
}
/* returns a pointer just after the first occurrence of tag, or 0 */
static const char *find_tag(const char *s, uint32 n, const char *tag)
{
    uint32 tl = 0u;
    uint32 i;
    uint32 k;
    while (tag[tl] != '\0')
    {
        tl++;
    }
    for (i = 0u; (i + tl) <= n; i++)
    {
        k = 0u;
        while ((k < tl) && (s[i + k] == tag[k]))
        {
            k++;
        }
        if (k == tl)
        {
            return &s[i + tl];
        }
    }
    return (const char *)0;
}
static uint32 reply_ok(const uint8 *rx, uint32 n)
{
    return (find_tag((const char *)rx, n, "OK") != (const char *)0) ? 1u : 0u; }
/* "123.45" with decimals=1 -> 1234 (value x 10^decimals, extra digits dropped) */
static int32 parse_fixed(const char *s, uint32 decimals)
{
    int32 neg = 0;
    int32 v = 0;
    uint32 d = 0u;
    if (*s == '-')
    {
        neg = 1;
        s++;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        v = (v * 10) + (int32)(*s - '0');
        s++;
    }
    if (*s == '.')
    {
        s++;
        while ((*s >= '0') && (*s <= '9') && (d < decimals))
        {
            v = (v * 10) + (int32)(*s - '0');
            d++;
            s++;
        }
    }
    while (d < decimals)
    {
        v *= 10;
        d++;
    }
    return (neg != 0) ? -v : v;
}
/* "ddmm.mmmmmm" (deg_digits = 2) or "dddmm.mmmmmm" (deg_digits = 3) -> degrees x 1e7 */
static int32 parse_coord_e7(const char *s, uint32 deg_digits)
{
    uint32 deg = 0u;
    uint32 mint = 0u;
    uint32 frac = 0u;
    uint32 fd = 0u;
    uint32 i;
    for (i = 0u; i < deg_digits; i++)
    {
        if ((*s < '0') || (*s > '9'))
        {
            return 0;
        }
        deg = (deg * 10u) + (uint32)(*s - '0');
        s++;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        mint = (mint * 10u) + (uint32)(*s - '0');
        s++;
    }
    if (*s == '.')
    {
        s++;
        while ((*s >= '0') && (*s <= '9') && (fd < 6u))
        {
            frac = (frac * 10u) + (uint32)(*s - '0');
            fd++;
            s++;
        }
    }
    while (fd < 6u)
    {
        frac *= 10u;
        fd++;
    }
    /* minutes x1e6 / 6 = degrees x1e7 */
    return (int32)((deg * 10000000u) + (((mint * 1000000u) + frac) / 6u));
}
/* copies the line after tag into line[] and splits it on commas.
* returns the total number of fields (can be larger than max_f; only max_f pointers are stored),
* or 0 if the tag is not in the reply */
static uint32 split_reply(const uint8 *rx, uint32 n, const char *tag,
                         char *line, char **f, uint32 max_f)
{
    const char *p = find_tag((const char *)rx, n, tag);
    uint32 len = 0u;
    uint32 nf = 1u;
    uint32 i;
    if (p == (const char *)0)
    {
        return 0u;
    }
    while (*p == ' ')
    {
        p++;
    }
    while ((*p != '\0') && (*p != '\r') && (*p != '\n') && (len < (LINE_MAX - 1u)))
    {
        line[len] = *p;
        len++;
        p++;
    }
    line[len] = '\0';
    f[0] = line;
    for (i = 0u; i < len; i++)
    {
        if (line[i] == ',')
        {
            line[i] = '\0';
            if (nf < max_f)
            {
                f[nf] = &line[i + 1u];
            }
            nf++;
        }
    }
    return nf;
}
/* +CGPSINFO: lat,N/S,lon,E/W,date,time,alt,speed,course  (unchanged logic from v3) */
static void parse_cgpsinfo(const uint8 *rx, uint32 n)
{
    char line[LINE_MAX];
    char *f[9];
    uint32 nf = split_reply(rx, n, "+CGPSINFO:", line, f, 9u);
    if ((nf < 9u) || (f[0][0] == '\0'))
    {
        g_gnss_fix = 0u;                    /* tag missing or empty fields: no fix yet */
        return;
    }
    g_lat_e7 = parse_coord_e7(f[0], 2u);
    if (f[1][0] == 'S')
    {
        g_lat_e7 = -g_lat_e7;
    }
    g_lon_e7 = parse_coord_e7(f[2], 3u);
    if (f[3][0] == 'W')
    {
        g_lon_e7 = -g_lon_e7;
    }
    g_date_ddmmyy = (uint32)parse_fixed(f[4], 0u);
    g_time_hhmmss = (uint32)parse_fixed(f[5], 0u);
    g_alt_dm      = parse_fixed(f[6], 1u);
    g_speed_x100  = parse_fixed(f[7], 2u);
    g_course_x100 = parse_fixed(f[8], 2u);
    g_speed_kmh_x100 = (g_speed_x100 * 1852) / 1000;   /* knots -> km/h */
    g_gnss_fix = 1u;
    g_last_fix_poll = g_poll_count;
    g_gnss_updates++;
}
static void clear_fix_quality(void)
{
    g_fix_mode     = 0u;
    g_sats_gps     = 0u;
    g_sats_glonass = 0u;
    g_sats_beidou  = 0u;
    g_sats_used    = 0u;
    g_pdop_x10     = 0;
    g_hdop_x10     = 0;
    g_vdop_x10     = 0;
    g_fix_2d_ok    = 0u;
    g_fix_3d_ok    = 0u;
    g_fix_good     = 0u;
}
/* +CGNSSINFO: mode,GPS,GLONASS,BEIDOU,lat,N/S,lon,E/W,date,time,alt,speed,course,PDOP,HDOP,VDOP
* Only the quality fields are taken here; position still comes from +CGPSINFO. * No fix, wrong format or missing reply only clears the quality flags. */
static void parse_cgnssinfo(const uint8 *rx, uint32 n)
{
    char line[LINE_MAX];
    char *f[CGNSSINFO_FIELDS];
    uint32 nf = split_reply(rx, n, "+CGNSSINFO:", line, f, CGNSSINFO_FIELDS);
    g_cgnss_fields = nf;
    if (nf == 0u)
    {
        clear_fix_quality();               /* no +CGNSSINFO line in the reply */
        return;
    }
    g_cgnss_format_ok = (nf == CGNSSINFO_FIELDS) ? 1u : 0u;
    if ((g_cgnss_format_ok == 0u) || (f[0][0] == '\0'))
    {
        clear_fix_quality();               /* no fix yet, or a layout this code does not know */
        return;
    }
    g_fix_mode     = (uint32)parse_fixed(f[0], 0u);
    g_sats_gps     = (uint32)parse_fixed(f[1], 0u);
    g_sats_glonass = (uint32)parse_fixed(f[2], 0u);
    g_sats_beidou  = (uint32)parse_fixed(f[3], 0u);
    g_pdop_x10     = parse_fixed(f[13], 1u);
    g_hdop_x10     = parse_fixed(f[14], 1u);
    g_vdop_x10     = parse_fixed(f[15], 1u);
    g_sats_used    = g_sats_gps + g_sats_glonass + g_sats_beidou;
    if ((g_sats_used_min == 0u) || (g_sats_used < g_sats_used_min))
    {
        g_sats_used_min = g_sats_used;
    }
    if (g_sats_used > g_sats_used_max)
    {
        g_sats_used_max = g_sats_used;
    }
    g_fix_2d_ok = ((g_fix_mode >= 2u) && (g_sats_used >= GNSS_MIN_SATS_2D)) ? 1u : 0u;
    g_fix_3d_ok = ((g_fix_mode == 3u) && (g_sats_used >= GNSS_MIN_SATS_3D)) ? 1u : 0u;
    g_fix_good  = ((g_fix_3d_ok != 0u) && (g_sats_used >= GNSS_GOOD_SATS) &&
                  (g_hdop_x10 > 0) && (g_hdop_x10 < GNSS_GOOD_HDOP_X10)) ? 1u : 0u;
    g_cgnss_updates++;
}
/* sends AT until OK; returns 1 on OK, 0 after 'tries' attempts */
static uint32 wait_for_ok(uint8 *rx, uint32 tries)
{
    uint32 attempt;
    uint32 n;
    for (attempt = 1u; attempt <= tries; attempt++)
    {
        n = do_cmd("AT\r", rx);
        if (reply_ok(rx, n) != 0u)
        {
            return 1u;
        }
        delay_loop(DELAY_500MS);
    }
    return 0u;
}
/* AT+CGNSSMODE? -> g_cnss_*; returns 1 if it could be read */
static uint32 gnss_read_mode(uint8 *rx)
{
    uint32 n = do_cmd("AT+CGNSSMODE?\r", rx);
    const char *p = find_tag((const char *)rx, n, "+CGNSSMODE:");
    publish(g_cgnssmode, rx, n);
    g_cnss_mode_valid = 0u;
    if (p == (const char *)0)
    {
        return 0u;
    }
    while (*p == ' ')
    {
        p++;
    }
    if ((*p < '0') || (*p > '9'))
    {
        return 0u;
    }
    g_cnss_mode = (uint32)parse_fixed(p, 0u);
    while ((*p >= '0') && (*p <= '9'))
    {
        p++;
    }
    if (*p == ',')
    {
        p++;
        g_cnss_dpo = (uint32)parse_fixed(p, 0u);
    }
    g_cnss_glonass = ((g_cnss_mode & 1u) != 0u) ? 1u : 0u;
    g_cnss_beidou  = ((g_cnss_mode & 2u) != 0u) ? 1u : 0u;
    g_cnss_galileo = ((g_cnss_mode & 4u) != 0u) ? 1u : 0u;
    g_cnss_qzss    = ((g_cnss_mode & 8u) != 0u) ? 1u : 0u;
    g_cnss_mode_ok = ((g_cnss_mode == GNSS_MODE_WANTED) && (g_cnss_dpo == GNSS_DPO_WANTED)) ? 1u : 0u;
    g_cnss_mode_valid = 1u;
    return 1u;
}
/* Done once at start-up. If the mode differs and GNSS_SET_MODE is 1: stop GNSS, set the mode,
* reboot the module, wait for it, echo off again. Any failure just leaves the module as it was. */
static void gnss_apply_mode(uint8 *rx)
{
    uint32 n;
    if (gnss_read_mode(rx) == 0u)
    {
        return;                            /* could not read it: leave the module alone */
    }
    if ((GNSS_SET_MODE == 0u) || (g_cnss_mode_ok != 0u))
    {
        return;
    }
    g_uart_stage = 4u;
    (void)do_cmd("AT+CGPS=0\r", rx);       /* the mode can only be changed with GNSS off */
    delay_loop(DELAY_1S);
    delay_loop(DELAY_1S);
    delay_loop(DELAY_1S);
    n = do_cmd(GNSS_MODE_CMD, rx);
    if (reply_ok(rx, n) == 0u)
    {
        g_cnss_mode_set_errors++;          /* keep going with the old mode */
        return;
    }
    (void)do_cmd("AT+CRESET\r", rx);       /* new mode takes effect after a reboot */
    g_module_resets++;
    delay_loop(DELAY_1S);
    delay_loop(DELAY_1S);
    delay_loop(DELAY_1S);
    delay_loop(DELAY_1S);
    delay_loop(DELAY_1S);
    if (wait_for_ok(rx, AT_RETRIES_RESET) != 0u)
    {
        (void)do_cmd("ATE0\r", rx);        /* echo comes back on after a reboot */
        (void)gnss_read_mode(rx);
    }
    /* if the module is still booting, the main loop keeps polling and the
    * 30-poll check starts GNSS once it answers */
}
static void gnss_check_start(uint8 *rx)
{
    uint32 n = do_cmd("AT+CGPS?\r", rx);
    if (find_tag((const char *)rx, n, "+CGPS: 0") != (const char *)0)
    {
        n = do_cmd("AT+CGPS=1,1\r", rx);
        if (reply_ok(rx, n) != 0u)
        {
            g_gnss_starts++;
        }
        else
        {
            g_gnss_start_errors++;
        }
    }
}
/* =====================================================================
*                 IMU - ASM330LHH on LPSPI1 (from the IMU main.c)
* ===================================================================== */
static void delay(volatile uint32_t n)
{
    while (n--) { }
}
static uint8_t spi_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    g_spi_ret = (uint32_t)Lpspi_Ip_SyncTransmit(IMU_SPI_DEVICE, tx, rx, len, SPI_TIMEOUT);
    if (g_spi_ret != (uint32_t)LPSPI_IP_STATUS_SUCCESS)
    {
        capture_diag();
        return 0u;
    }
    return 1u;
}
/* Read n bytes (n <= 15) starting at reg. Returns 1 on success. */
static uint8_t imu_read(uint8_t reg, uint8_t *data, uint8_t n)
{
    uint8_t tx[16] = { 0u };
    uint8_t rx[16] = { 0u };
    uint8_t i;
    tx[0] = (uint8_t)(reg | SPI_READ_BIT);
    if (spi_xfer(tx, rx, (uint16_t)(n + 1u)) == 0u)
    {
        return 0u;
    }
    for (i = 0u; i < n; i++)
    {
        data[i] = rx[i + 1u];       /* rx[0] is the byte clocked in during the address */
    }
    return 1u;
}
static uint8_t imu_write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2];
    uint8_t rx[2] = { 0u, 0u };
    tx[0] = (uint8_t)(reg & 0x7Fu);
    tx[1] = value;
    return spi_xfer(tx, rx, 2u);
}
static int16_t to_i16(uint8_t lo, uint8_t hi)
{
    return (int16_t)(((uint16_t)hi << 8) | lo);
}
/* Peripheral set-up + steps 1..3 of the IMU main(), unchanged.
* Only change: "for (;;) { }" after an error is now "return 0u", so GNSS/MQTT keep running.
* (Clock_Ip_Init and Siul2_Port_Ip_Init are done once in main().) */
static uint8_t imu_setup(void)
{
    uint8_t v = 0u;
    uint32_t t;
    g_init_ret = (uint32_t)Lpspi_Ip_Init(IMU_SPI_PHY_CONFIG);
    g_mode_ret = (uint32_t)Lpspi_Ip_UpdateTransferMode(IMU_SPI_INSTANCE, LPSPI_IP_POLLING);
    g_frame_before = (uint32_t)IMU_SPI_DEVICE->DeviceParams->FrameSize;
    g_frame_ret = (uint32_t)Lpspi_Ip_UpdateFrameSize(IMU_SPI_DEVICE, 8u);   /* force 8-bit frames */
    delay(3000000u);                       /* let the IMU finish power-up */
    /* 1. Identify the device */
    if (imu_read(REG_WHO_AM_I, &v, 1u) == 0u)
    {
        g_status = 1u;
        return 0u;
    }
    g_who_am_i = v;
    if (v != WHO_AM_I_EXPECTED)
    {
        g_status = 2u;
        return 0u;
    }
    /* 2. Software reset, wait for the reset bit to clear */
    (void)imu_write(REG_CTRL3_C, 0x01u);
    for (t = 0u; t < 100000u; t++)
    {
        if ((imu_read(REG_CTRL3_C, &v, 1u) != 0u) && ((v & 0x01u) == 0u))
        {
            break;
        }
    }
    /* 3. Configure: BDU on + register auto-increment, 104 Hz, +-2 g, +-250 dps */
    (void)imu_write(REG_CTRL3_C,  0x44u);
    (void)imu_write(REG_CTRL1_XL, 0x40u);
    (void)imu_write(REG_CTRL2_G,  0x40u);
    return 1u;
}
/* Step 4 of the IMU main(): one pass of its for(;;) loop body, unchanged
* (the delay(20000u) that followed it is in imu_window()). */
static void imu_poll(void)
{
    uint8_t raw[12];
    uint8_t status;
    /* 4. Poll for new data and read it */
    if (imu_read(REG_STATUS, &status, 1u) == 0u)
    {
        g_status = 1u;
    }
    else if ((status & 0x03u) == 0x03u)    /* accel and gyro data ready */
    {
        if (imu_read(REG_OUTX_L_G, raw, 12u) != 0u)
        {
            g_gyro[0]  = to_i16(raw[0],  raw[1]);
            g_gyro[1]  = to_i16(raw[2],  raw[3]);
            g_gyro[2]  = to_i16(raw[4],  raw[5]);
            g_accel[0] = to_i16(raw[6],  raw[7]);
            g_accel[1] = to_i16(raw[8],  raw[9]);
            g_accel[2] = to_i16(raw[10], raw[11]);
            g_samples++;
            g_status = 0u;
        }
        else
        {
            g_status = 1u;
        }
    }
}
/* ---------------- IMU output to the laptop (LPUART3) ---------------- */
/* raw -> mg (0.061 mg/LSB at +-2 g) and raw -> mdps (8.75 mdps/LSB at 250 dps), output only */
static int32 imu_accel_mg(uint32 axis)
{
    return ((int32)g_accel[axis] * 61) / 1000;
}
static int32 imu_gyro_mdps(uint32 axis)
{
    return ((int32)g_gyro[axis] * 875) / 100;
}
/* signed number for the console */
static void con_i32(int32 v)
{
    if (v < 0)
    {
        con_putc('-');
        con_u32((uint32)(-v));
    }
    else
    {
        con_u32((uint32)v);
    }
}
static void con_kv_i32(const char *key, int32 v)
{
    con_putc(' ');
    con_str(key);
    con_putc('=');
    con_i32(v);
}
/* "IMU,seq,ax_mg,ay_mg,az_mg,gx_mdps,gy_mdps,gz_mdps,status,0,0,0" (same format as v10) */
static void con_imu_frame(void)
{
    uint32 axis;
    con_str("IMU,");
    con_u32(g_samples);
    for (axis = 0u; axis < 3u; axis++)
    {
        con_putc(',');
        con_i32(imu_accel_mg(axis));
    }
    for (axis = 0u; axis < 3u; axis++)
    {
        con_putc(',');
        con_i32(imu_gyro_mdps(axis));
    }
    con_putc(',');
    con_u32((uint32)g_status);
    con_str(",0,0,0\r\n");
}
/* "IMU seq=1234 ok=1 status=0 ax=-12 ay=5 az=1002 gx=-140 gy=70 gz=0 who=107" * one per poll on the console (LPUART3); ax..az in mg, gx..gz in mdps */
static void con_imu_line(void)
{
    con_str("IMU");
    con_kv_u32("seq", g_samples);
    con_kv_u32("ok", g_imu_ok);
    con_kv_u32("status", (uint32)g_status);
    con_kv_i32("ax", imu_accel_mg(0u));
    con_kv_i32("ay", imu_accel_mg(1u));
    con_kv_i32("az", imu_accel_mg(2u));
    con_kv_i32("gx", imu_gyro_mdps(0u));
    con_kv_i32("gy", imu_gyro_mdps(1u));
    con_kv_i32("gz", imu_gyro_mdps(2u));
    con_kv_u32("who", (uint32)g_who_am_i);
    con_str("\r\n");
}
/* replaces delay_loop(DELAY_1S) at the end of each GNSS poll: the IMU main.c loop
* (imu_poll + delay(20000u)) runs IMU_LOOPS_PER_POLL times, about 1 s */
#if (CAN_ENABLE != 0u)
static void can_service(void);             /* v13: defined in the CAN block below */
#endif
static void imu_window(void)
{
    uint32 i;
    uint32 last = g_samples;
    if (g_imu_ok == 0u)
    {
#if (CAN_ENABLE != 0u)
        for (i = 0u; i < 1000u; i++)       /* v13: the same ~1 s, cut in 1000 steps so CAN is read */
        {
            can_service();
            delay_loop(DELAY_1S / 1000u);
        }
#else
        delay_loop(DELAY_1S);              /* no IMU: behave exactly like the GNSS code */
#endif
        return;
    }
    for (i = 0u; i < IMU_LOOPS_PER_POLL; i++)
    {
#if (CAN_ENABLE != 0u)
        can_service();                     /* v13: read the CAN mailboxes, 5 s store when due */
#endif
        imu_poll();
        if ((g_samples != last) && ((g_samples % TELEMETRY_SAMPLE_DIVIDER) == 0u))
        {
            con_imu_frame();
        }
        last = g_samples;
        delay(20000u);
    }
}
/* =====================================================================
*                 Shared by the MQTT JSON
* ===================================================================== */
static uint32 days_in_month(uint32 y, uint32 m)
{
    static const uint8 dim[12] = { 31u, 28u, 31u, 30u, 31u, 30u, 31u, 31u, 30u, 31u, 30u, 31u };
    if ((m < 1u) || (m > 12u))
    {
        return 30u;
    }
    if ((m == 2u) && ((((y % 4u) == 0u) && ((y % 100u) != 0u)) || ((y % 400u) == 0u)))
    {
        return 29u;
    }
    return (uint32)dim[m - 1u];
}
/* YYYY-MM-DDTHH:MM:SS */
static void sb_datetime(sb_t *s, uint32 y, uint32 mo, uint32 d, uint32 hh, uint32 mi, uint32 ss)
{
    sb_u32w(s, y, 4u);
    sb_putc(s, '-');
    sb_u32w(s, mo, 2u);
    sb_putc(s, '-');
    sb_u32w(s, d, 2u);
    sb_putc(s, 'T');
    sb_u32w(s, hh, 2u);
    sb_putc(s, ':');
    sb_u32w(s, mi, 2u);
    sb_putc(s, ':');
    sb_u32w(s, ss, 2u);
}
/* signed whole number */
static void sb_i32(sb_t *s, int32 v)
{
    if (v < 0)
    {
        sb_putc(s, '-');
        sb_u32w(s, (uint32)(-v), 1u);
    }
    else
    {
        sb_u32w(s, (uint32)v, 1u);
    }
}
/* ,"imu_ok":1,"imu_seq":1234,"ax_mg":-12,...,"imu_status":0  (appended to the MQTT JSON) */
static void sb_imu_json(sb_t *s)
{
    sb_str(s, ",\"imu_ok\":");
    sb_u32w(s, g_imu_ok, 1u);
    sb_str(s, ",\"imu_seq\":");
    sb_u32w(s, g_samples, 1u);
    sb_str(s, ",\"ax_mg\":");
    sb_i32(s, imu_accel_mg(0u));
    sb_str(s, ",\"ay_mg\":");
    sb_i32(s, imu_accel_mg(1u));
    sb_str(s, ",\"az_mg\":");
    sb_i32(s, imu_accel_mg(2u));
    sb_str(s, ",\"gx_mdps\":");
    sb_i32(s, imu_gyro_mdps(0u));
    sb_str(s, ",\"gy_mdps\":");
    sb_i32(s, imu_gyro_mdps(1u));
    sb_str(s, ",\"gz_mdps\":");
    sb_i32(s, imu_gyro_mdps(2u));
    sb_str(s, ",\"imu_status\":");
    sb_u32w(s, (uint32)g_status, 1u);
}
/* =====================================================================
*        v12: SD card CSV log, one row = the same fields as the MQTT JSON
* ===================================================================== */
#define CSV_HEADER \
"dev,poll,fix,utc,ist,lat,lon,alt_m,speed_kmh,course_deg,hdop,upd,last_update," \
    "imu_ok,imu_seq,ax_mg,ay_mg,az_mg,gx_mdps,gy_mdps,gz_mdps,imu_status\r\n"


/* builds one CSV row (ending in \r\n) from the same values and the same rules as build_json() */
static uint32 build_csv_row(char *out, uint32 max)
{
    sb_t s;
    uint32 y  = 2000u + (g_date_ddmmyy % 100u);
    uint32 mo = (g_date_ddmmyy / 100u) % 100u;
    uint32 dd = g_date_ddmmyy / 10000u;
    uint32 hh = g_time_hhmmss / 10000u;
    uint32 mi = (g_time_hhmmss / 100u) % 100u;
    uint32 ss = g_time_hhmmss % 100u;
    uint32 iy;
    uint32 imo;
    uint32 idd;
    uint32 ihh;
    uint32 imi;
    uint32 upd;
    int32 lat6;
    int32 lon6;
    int32 spd10;
    if (g_date_ddmmyy == 0u)               /* never had a UTC date: the epoch, fix=0 tells it is not valid */
    {
        y = 1970u; mo = 1u; dd = 1u; hh = 0u; mi = 0u; ss = 0u;
    }
    /* IST = UTC + 5 h 30 min, with day / month / year roll-over */
    iy = y; imo = mo; idd = dd; ihh = hh + 5u; imi = mi + 30u;
    if (imi >= 60u)
    {
        imi -= 60u;
        ihh++;
    }
    if (ihh >= 24u)
    {
        ihh -= 24u;
        idd++;
        if (idd > days_in_month(iy, imo))
        {
            idd = 1u;
            imo++;
            if (imo > 12u)
            {
                imo = 1u;
                iy++;
            }
        }
    }
    /* e7 -> 6 decimals, rounded */
    lat6 = (g_lat_e7 >= 0) ? ((g_lat_e7 + 5) / 10) : -(((-g_lat_e7) + 5) / 10);
    lon6 = (g_lon_e7 >= 0) ? ((g_lon_e7 + 5) / 10) : -(((-g_lon_e7) + 5) / 10);
    spd10 = (g_speed_kmh_x100 + 5) / 10;
    if (spd10 < 0)
    {
        spd10 = 0;
    }
    upd = (g_gnss_fix != 0u) ? 0u : (g_poll_count - g_last_fix_poll);
    sb_init(&s, out, max);
    sb_str(&s, MQTT_DEVICE_ID ",");                         /* dev */
    sb_u32w(&s, g_poll_count, 1u);                         /* poll */
    sb_putc(&s, ',');
    sb_u32w(&s, (g_gnss_fix != 0u) ? 1u : 0u, 1u);         /* fix */
    sb_putc(&s, ',');
    sb_datetime(&s, y, mo, dd, hh, mi, ss);                /* utc */
    sb_str(&s, "Z,");
    sb_datetime(&s, iy, imo, idd, ihh, imi, ss);           /* ist */
    sb_str(&s, "+05:30,");
    sb_fixed(&s, lat6, 1000000u);                          /* lat */
    sb_putc(&s, ',');
    sb_fixed(&s, lon6, 1000000u);                          /* lon */
    sb_putc(&s, ',');
    sb_fixed(&s, g_alt_dm, 10u);                           /* alt_m */
    sb_putc(&s, ',');
    sb_fixed(&s, spd10, 10u);                              /* speed_kmh */
    sb_putc(&s, ',');
    sb_fixed(&s, g_course_x100, 100u);                     /* course_deg */
    sb_putc(&s, ',');
    sb_fixed(&s, g_hdop_x10, 10u);                         /* hdop */
    sb_putc(&s, ',');
    sb_u32w(&s, upd, 1u);                                  /* upd */
    sb_putc(&s, ',');
    sb_datetime(&s, y, mo, dd, hh, mi, ss);                /* last_update */
    sb_str(&s, "Z,");
    sb_u32w(&s, g_imu_ok, 1u);                             /* imu_ok */
    sb_putc(&s, ',');
    sb_u32w(&s, g_samples, 1u);                            /* imu_seq */
    sb_putc(&s, ',');
    sb_i32(&s, imu_accel_mg(0u));                          /* ax_mg */
    sb_putc(&s, ',');
    sb_i32(&s, imu_accel_mg(1u));                          /* ay_mg */
    sb_putc(&s, ',');
    sb_i32(&s, imu_accel_mg(2u));                          /* az_mg */
    sb_putc(&s, ',');
    sb_i32(&s, imu_gyro_mdps(0u));                         /* gx_mdps */
    sb_putc(&s, ',');
    sb_i32(&s, imu_gyro_mdps(1u));                         /* gy_mdps */
    sb_putc(&s, ',');
    sb_i32(&s, imu_gyro_mdps(2u));                         /* gz_mdps */
    sb_putc(&s, ',');
    sb_u32w(&s, (uint32)g_status, 1u);                     /* imu_status */
    sb_str(&s, "\r\n");
    return s.n;
}
#if (SD_LOG_ENABLE != 0u)
#include "ff.h"                            /* FatFs, the same source set as your SD card project */
static FATFS g_fs;
static FIL   g_log_file;
/* SD fix: a new pair of files for every start, old files are never reopened
 * after a restart: LOG0001.CSV + CAN0001.CSV, then LOG0002.CSV + CAN0002.CSV ... */
static char g_log_name[] = "LOG0001.CSV";
static char g_can_name[] = "CAN0001.CSV";
static uint8 g_sd_named = 0u;          /* 1 = this start already has its files */
volatile uint32 g_sd_file_no;          /* number of the files in use (watch this) */


/* "LOG0042.CSV" with prefix "LOG" -> 42, any other name -> 0 */
static uint32 sd_file_number(const char *name, const char *prefix)
{
    uint32 i;
    uint32 v = 0u;


    for (i = 0u; i < 3u; i++)
    {
        if (name[i] != prefix[i]) { return 0u; }
    }
    for (i = 3u; i < 7u; i++)
    {
        if ((name[i] < '0') || (name[i] > '9')) { return 0u; }
        v = (v * 10u) + (uint32)(name[i] - '0');
    }
    return (name[7] == '.') ? v : 0u;
}


/* finds the highest LOG/CAN number on the card and sets the next names */
static FRESULT sd_next_names(void)
{
    DIR dir;
    FILINFO info;
    FRESULT fr;
    uint32 highest = 0u;
    uint32 n;
    uint32 i;


    fr = f_opendir(&dir, "");
    if (fr != FR_OK) { return fr; }


    for (;;)
    {
        fr = f_readdir(&dir, &info);
        if ((fr != FR_OK) || (info.fname[0] == '\0')) { break; }


        n = sd_file_number(info.fname, "LOG");
        if (n > highest) { highest = n; }
        n = sd_file_number(info.fname, "CAN");
        if (n > highest) { highest = n; }
    }
    (void)f_closedir(&dir);


    if (fr != FR_OK) { return fr; }
    if (highest >= 9999u) { return FR_DENIED; }


    n = highest + 1u;
    g_sd_file_no = n;
    for (i = 6u; i >= 3u; i--)
    {
        g_log_name[i] = (char)('0' + (n % 10u));
        g_can_name[i] = g_log_name[i];
        n /= 10u;
    }
    return FR_OK;
}


/* mount the card, open LOG.CSV for appending, write the header if the file is new */
static uint32 sd_open(void)
{
    FRESULT fr;
    UINT bw;


    fr = f_mount(&g_fs, "", 1);
    if ((fr == FR_OK) && (g_sd_named == 0u))
    {
        fr = sd_next_names();           /* only once per start */
    }
    if (fr == FR_OK)
    {
        /* after an SD error in the same run, carry on in the same file */
        fr = f_open(&g_log_file, g_log_name, FA_OPEN_APPEND | FA_WRITE);
    }
    if ((fr == FR_OK) && (f_size(&g_log_file) == 0u))
    {
        fr = f_write(&g_log_file, CSV_HEADER, (UINT)(sizeof(CSV_HEADER) - 1u), &bw);
        if ((fr == FR_OK) && (bw != (UINT)(sizeof(CSV_HEADER) - 1u)))
        {
            fr = FR_DENIED;                /* card full */
        }
        if (fr == FR_OK)
        {
            fr = f_sync(&g_log_file);
        }
    }
    g_sd_last_fr = (uint32)fr;
    if (fr != FR_OK)
    {
        (void)f_mount((FATFS *)0, "", 0); /* unmount, the next try starts clean */
        con_status("SD LOG.CSV not open (mount/open failed, see g_sd_last_fr)");
        return 0u;
    }
    g_sd_named = 1u;
    con_status("SD LOG.CSV open");
    con_status(g_log_name);               /* which file is in use */
    return 1u;
}
/* append one row; f_sync after every row so a power cut loses at most the row being written */
static void sd_write_row(const char *row, uint32 len)
{
    FRESULT fr;
    UINT bw = 0u;
    if (g_sd_ok == 0u)
    {
        if (g_poll_count < g_sd_next_try)
        {
            return;
        }
        g_sd_ok = sd_open();
        if (g_sd_ok == 0u)
        {
            g_sd_errors++;
            g_sd_next_try = g_poll_count + SD_RETRY_POLLS;
            return;
        }
    }
    fr = f_write(&g_log_file, row, (UINT)len, &bw);
    if ((fr == FR_OK) && (bw != (UINT)len))
    {
        fr = FR_DENIED;                    /* card full */
    }
    if (fr == FR_OK)
    {
        fr = f_sync(&g_log_file);
    }
    g_sd_last_fr = (uint32)fr;
    if (fr == FR_OK)
    {
        g_sd_rows++;
    }
    else
    {
        g_sd_errors++;
        (void)f_close(&g_log_file);
        (void)f_mount((FATFS *)0, "", 0);
        g_sd_ok = 0u;
        g_sd_next_try = g_poll_count + SD_RETRY_POLLS;
        con_status("SD LOG.CSV not open (write failed, card will be reopened)");
    }
}
#endif /* SD_LOG_ENABLE */
/* called once per poll: every SD_LOG_PERIOD_POLLS polls build one row, print it, write it to the card.
* Runs whether or not there is a fix, a network or an MQTT connection. */
static void log_service(void)
{
    uint32 len;
    if ((g_poll_count % SD_LOG_PERIOD_POLLS) != 0u)
    {
        return;
    }
    len = build_csv_row(g_csv, sizeof(g_csv));
    g_log_rows++;
    con_str("CSV ");                       /* row already ends in \r\n */
    con_str(g_csv);
#if (SD_LOG_ENABLE != 0u)
    sd_write_row(g_csv, len);
#else
    (void)len;
#endif
}
/* =====================================================================
*   v13: CAN -> CAN.CSV (from the CAN logger main.c, same logic)
*   v14: EVERY ID on the bus is kept, not only 0x400 / 0x401 / 0x163. The first frame of a new ID
*   gets it a "latest frame" slot (up to MAX_CAN_IDS IDs); later frames of that ID replace it.
*   Every 5 s the slots that got a new frame are written (one line per ID) + one f_sync,
*   and the same sample is handed to mqtt_service() for the cloud.
* ===================================================================== */
#if (CAN_ENABLE != 0u)
#if (CAN_EXT_RX_MB > NUM_RX_MB)
#error "CAN_EXT_RX_MB must not be larger than NUM_RX_MB"
#endif
#if (NUM_RX_MB > 32U)
#error "NUM_RX_MB max is 32 (g_canMbFail is a 32-bit mask)"
#endif
#if (MAX_CAN_IDS > 254U)
#error "MAX_CAN_IDS max is 254 (slot index is 8-bit, 0xFF = no slot)"
#endif
/* v14: mailbox mb receives 29-bit IDs when it is one of the last CAN_EXT_RX_MB mailboxes */
#define CAN_MB_IS_EXT(mb)   ((uint32_t)(mb) >= (uint32_t)(NUM_RX_MB - CAN_EXT_RX_MB))
typedef struct {
    uint32_t ts_ms;
    uint32_t id;
    uint8_t  dlc;
    uint8_t  ext;                                 /* v14: 1 = 29-bit ID, 0 = 11-bit ID */
    uint8_t  data[8];
    uint32_t cnt;                                 /* v14: frames of this ID since the last 5 s store */
} CanRecord_t;
/* One "latest frame" slot per ID seen on the bus (v14: filled in the order the IDs first appear).
* Written by Latest_Store(), read by Store_Sample(). */
static volatile CanRecord_t latest[MAX_CAN_IDS];
static volatile uint8_t     latestNew[MAX_CAN_IDS];   /* 1 = a frame arrived since the last store */
/* Debug watch variables (same names as the CAN main.c where the meaning is the same) */
volatile uint32_t g_cbCount   = 0U;
volatile uint32_t g_rxCount   = 0U;              /* all frames received from the bus */
volatile uint32_t g_lastEvent = 0xFFU;
volatile int      g_canSdFr   = -1;              /* last FatFs result of CAN.CSV, 0 = OK (was g_sdFr) */
static   uint8_t  canSdOk     = 0U;              /* 1 = CAN.CSV open (was sdOk) */
/* DBG: FlexCAN registers (hex) */
volatile uint32_t g_iflag1 = 0U, g_esr1 = 0U, g_mcr = 0U;
/* STORE: watch these to check the 5 s timing */
volatile uint32_t g_sampleCount    = 0U;   /* lines stored on the SD card so far          */
volatile uint32_t g_nextStoreInMs  = 0U;   /* countdown to the next store (5000 -> 0)     */
volatile uint32_t g_storeStartTick = 0U;   /* g_msTick when the last store ran */
volatile uint32_t g_lastStoredTs   = 0U;   /* arrival time (ms) of the last stored frame  */
volatile uint32_t g_lastStoredId   = 0U;   /* CAN ID of the last stored frame */
volatile uint32_t g_ignored        = 0U;   /* frames overwritten before the 5 s store     */
volatile uint32_t g_skipCount      = 0U;   /* ID slots with no new frame (nothing stored) */
volatile uint32_t g_sdLost         = 0U;   /* samples not on the card because CAN.CSV was not open */
volatile uint32_t g_idCount[MAX_CAN_IDS];  /* v14: frames received per slot (slot ID = latest[i].id) */
volatile uint32_t g_canIds         = 0U;   /* v14: different IDs seen so far (slots in use)  */
volatile uint32_t g_canIdsFull     = 0U;   /* v14: frames of new IDs dropped, table full (raise MAX_CAN_IDS) */
volatile uint32_t g_canSampleIds   = 0U;   /* v14: IDs in the last 5 s sample */
volatile uint32_t g_canMbOk        = 0U;   /* v14: RX mailboxes that configured OK (should be NUM_RX_MB) */
volatile uint32_t g_canMbFail      = 0U;   /* v14: bit n = mailbox n failed to configure  */
volatile int32_t  g_canInitSt  = -1;
volatile int32_t  g_canStartSt = -1;
volatile int32_t  g_canOpenFr  = -1;       /* f_open result of CAN.CSV (was g_sdOpenFr)  */
static Flexcan_Ip_StateType   canState;
static Flexcan_Ip_MsgBuffType rxMsg[NUM_RX_MB];
static uint8_t                mbOk[NUM_RX_MB];   /* v14: 1 = mailbox armed, polled */
#if (SD_LOG_ENABLE != 0u)
static FIL canFile;                        /* CAN.CSV, on the volume g_fs mounted by sd_open() */
#endif
static uint32_t g_canLastStore = 0U;       /* lastStore of the CAN main.c */
static uint32_t g_canLastRetry = 0U;       /* lastRetry of the CAN main.c */
/* v13.1: the last 5 s sample, waiting to be published by mqtt_service() (main loop) */
static CanRecord_t       g_canPub[MAX_CAN_IDS];   /* v14: room for every ID */
static uint32_t          g_canPubN    = 0U;     /* frames in g_canPub */
static uint32_t          g_canPubTime = 0U;     /* g_msTick when the sample was taken */
static volatile uint8_t  g_canPubPending = 0U;  /* 1 = a sample is waiting to be published */
volatile uint32_t g_can_pubs        = 0U;       /* CAN samples published OK  */
volatile uint32_t g_can_pub_errors  = 0U;       /* CAN publishes that failed */
volatile uint32_t g_can_pub_dropped = 0U;       /* samples replaced before they could be published (MQTT down) */
extern volatile uint32_t g_msTick;         /* from your SysTick file (CAN_DATA_LOGGER project) */
extern void SysTick_Setup_1ms(void);
/* ----------------------------- text helpers ------------------------------- */
static char *put_dec(char *p, uint32_t v)
{
    char t[10]; uint8_t n = 0U;
    do { t[n++] = (char)('0' + (v % 10U)); v /= 10U; } while (v != 0U);
    while (n != 0U) { *p++ = t[--n]; }
    return p;
}
static char *put_hex(char *p, uint32_t v, uint8_t minDigits)
{
    static const char H[] = "0123456789ABCDEF";
    char t[8]; uint8_t n = 0U;
    do { t[n++] = H[v & 0xFU]; v >>= 4; } while (v != 0U);
    while (n < minDigits) { t[n++] = '0'; }
    while (n != 0U) { *p++ = t[--n]; }
    return p;
}
/* Build one CSV line "time_ms,id_hex,dlc,data", return its length. line must hold >= LINE_MAX_LEN bytes.
* v14: 11-bit IDs as 3 hex digits (e.g. 400), 29-bit IDs as 8 hex digits (e.g. 18FEF100) */
static uint32_t format_line(char *line, const CanRecord_t *r)
{
    char *p = line;
    p = put_dec(p, r->ts_ms);   *p++ = ',';
    p = put_hex(p, r->id, (r->ext != 0U) ? 8U : 3U);  *p++ = ',';
    p = put_dec(p, r->dlc);     *p++ = ',';
    for (uint8_t i = 0U; i < r->dlc; i++)
    {
        p = put_hex(p, r->data[i], 2U);
        if ((uint8_t)(i + 1U) < r->dlc) { *p++ = ' '; }
    }
    *p++ = '\r'; *p++ = '\n';
    return (uint32_t)(p - line);
}
/* v14: slot index of (id, ext). A new ID gets the next free slot. 0xFF = table full */
static uint8_t Slot_Find(uint32_t id, uint8_t ext)
{
    uint32_t i;
    for (i = 0U; i < g_canIds; i++)
    {
        if ((latest[i].id == id) && (latest[i].ext == ext)) { return (uint8_t)i; }
    }
    if (g_canIds >= MAX_CAN_IDS)
    {
        return 0xFFU;
    }
    i = g_canIds;                                /* first frame of this ID: new slot */
    latest[i].id  = id;
    latest[i].ext = ext;
    latest[i].cnt = 0U;
    latestNew[i]  = 0U;
    g_idCount[i]  = 0U;
    g_canIds++;
    return (uint8_t)i;
}
/* Remember the frame in mailbox mb in the slot of its ID (replaces the previous one) */
static void Latest_Store(uint8_t mb)
{
    uint8_t  ext  = CAN_MB_IS_EXT(mb) ? 1U : 0U;
    uint32_t id   = rxMsg[mb].msgId & ((ext != 0U) ? 0x1FFFFFFFUL : 0x7FFUL);
    uint8_t  len  = (uint8_t)rxMsg[mb].dataLen;
    uint8_t  slot = Slot_Find(id, ext);
    if (slot == 0xFFU)                           /* more than MAX_CAN_IDS different IDs */
    {
        g_canIdsFull++;
        return;
    }
    if (len > 8U) { len = 8U; }
    if (latestNew[slot] != 0U) { g_ignored++; }  /* the previous frame of this ID was never stored */
    latest[slot].ts_ms = g_msTick;
    latest[slot].dlc   = len;
    for (uint8_t i = 0U; i < len; i++) { latest[slot].data[i] = rxMsg[mb].data[i]; }
    latest[slot].cnt++;
    g_idCount[slot]++;
    latestNew[slot] = 1U;                        /* publish AFTER the data is written */
}
/* ----------------------- CAN RX callback (ISR context) -------------------- */
void CanCallback(uint8_t instance,
                Flexcan_Ip_EventType eventType,
                uint32_t buffIdx,
                const Flexcan_Ip_StateType *state)
{
    (void)state;
    g_cbCount++;
    g_lastEvent = (uint32_t)eventType;
    (void)instance; (void)buffIdx;
#if (CAN_USE_POLLING == 0)               /* in polling mode the main loop handles the frames */
    if ((eventType == FLEXCAN_EVENT_RX_COMPLETE) && (buffIdx < NUM_RX_MB))
    {
        g_rxCount++;
        Latest_Store((uint8_t)buffIdx);
        (void)FlexCAN_Ip_Receive(instance, (uint8_t)buffIdx, &rxMsg[buffIdx], FALSE);
    }
#endif
}
/* Polling receive: let the driver process each armed mailbox, then collect the frame */
static void Can_Poll(void)
{
    for (uint8_t mb = 0U; mb < NUM_RX_MB; mb++)
    {
        if (mbOk[mb] == 0U)                      /* v14: a mailbox that failed to configure is never read */
        {
            continue;
        }
        FlexCAN_Ip_MainFunctionRead(CAN_INSTANCE, mb);
        if (FlexCAN_Ip_GetTransferStatus(CAN_INSTANCE, mb) != FLEXCAN_STATUS_BUSY)
        {
            g_rxCount++;
            Latest_Store(mb);
            (void)FlexCAN_Ip_Receive(CAN_INSTANCE, mb, &rxMsg[mb],
TRUE);                    /* re-arm */
        }
    }
}
static void Can_Start(void)
{
    Flexcan_Ip_DataInfoType rxInfo = {
        .msg_id_type = FLEXCAN_MSG_ID_STD,
        .data_length = 8U,
        .is_polling  = (boolean)(CAN_USE_POLLING != 0),
        .is_remote   = FALSE
    };
    Flexcan_Ip_StatusType st = FlexCAN_Ip_Init(CAN_INSTANCE, &canState, &CAN_CTRL_CONFIG);
    g_canInitSt = (int32_t)st;
    FlexCAN_Ip_SetRxMaskType(CAN_INSTANCE, FLEXCAN_RX_MASK_INDIVIDUAL);
    g_canMbOk   = 0U;
    g_canMbFail = 0U;
    for (uint8_t mb = 0U; mb < NUM_RX_MB; mb++)
    {
        Flexcan_Ip_StatusType s1, s2, s3;
        /* v14: mailboxes 0..(NUM_RX_MB-CAN_EXT_RX_MB-1) = 11-bit IDs, the last CAN_EXT_RX_MB = 29-bit IDs */
        rxInfo.msg_id_type = CAN_MB_IS_EXT(mb) ? FLEXCAN_MSG_ID_EXT : FLEXCAN_MSG_ID_STD;
        s1 = FlexCAN_Ip_SetRxIndividualMask(CAN_INSTANCE, mb, 0x00000000UL);   /* accept all */
        s2 = FlexCAN_Ip_ConfigRxMb(CAN_INSTANCE, mb, &rxInfo, 0x0U);
        s3 = FlexCAN_Ip_Receive(CAN_INSTANCE, mb, &rxMsg[mb], (boolean) (CAN_USE_POLLING != 0));
        if ((s1 == FLEXCAN_STATUS_SUCCESS) && (s2 == FLEXCAN_STATUS_SUCCESS) && (s3 == FLEXCAN_STATUS_SUCCESS))
        {
            mbOk[mb] = 1U;
            g_canMbOk++;
        }
        else
        {
            mbOk[mb] = 0U;                       /* e.g. FlexCAN_Config0 has fewer message buffers */
            g_canMbFail |= (1UL << mb);
        }
    }
    st = FlexCAN_Ip_SetStartMode(CAN_INSTANCE);
    g_canStartSt = (int32_t)st;
}
/* Open CAN.CSV for appending (Sd_Open of the CAN main.c without the f_mount:
* the card is already mounted by the LOG.CSV code, g_sd_ok = 1). Header once when the file is new. */
static uint8_t Can_FileOpen(void)
{
#if (SD_LOG_ENABLE != 0u)
    FRESULT fr;
    if (g_sd_ok == 0u)                         /* card not mounted yet / LOG.CSV code is retrying */
    {
        return 0U;
    }
    fr = f_open(&canFile, g_can_name, FA_OPEN_APPEND | FA_WRITE);   /* SD fix */
    g_canSdFr   = (int)fr;
    g_canOpenFr = (int32_t)fr;
    if (fr != FR_OK) { return 0U; }
    if (f_size(&canFile) == 0U)
    {
        static const char hdr[] = "time_ms,id_hex,dlc,data\r\n";
        UINT bw;
        if (f_write(&canFile, hdr, sizeof(hdr) - 1U, &bw) != FR_OK)
        {
            (void)f_close(&canFile);
            return 0U;
        }
        (void)f_sync(&canFile);
    }
    con_status("SD CAN.CSV open");
    return 1U;
#else
    return 0U;
#endif
}
/* "CANST stored=.. rx=.. ids=.. sample=.. full=.. ignored=.. skip=.. lost=.. sd=.. fr=.. size=.. mbs=.. esr1=.."
* (replaces Tlm_Status / Tlm_Write / Tlm_Sync, once per 5 s store) */
static void con_can_status(void)
{
    con_str("CANST");
    con_kv_u32("stored", g_sampleCount);
    con_kv_u32("rx", g_rxCount);
    con_kv_u32("ids", g_canIds);                 /* v14: different IDs seen since start-up */
    con_kv_u32("sample", g_canSampleIds);        /* v14: IDs in this 5 s sample */
    con_kv_u32("full", g_canIdsFull);            /* v14: frames of IDs that did not fit (MAX_CAN_IDS) */
    con_kv_u32("ignored", g_ignored);
    con_kv_u32("skip", g_skipCount);
    con_kv_u32("lost", g_sdLost);
    con_kv_u32("sd", (uint32)canSdOk);
    con_kv_i32("fr", (int32)g_canSdFr);
#if (SD_LOG_ENABLE != 0u)
    con_kv_u32("size", (canSdOk != 0U) ? (uint32)f_size(&canFile) : 0u);
#endif
    con_kv_u32("mbs", g_canMbOk);                /* v14: working RX mailboxes */
    con_kv_u32("esr1", g_esr1);
    con_str("\r\n");
}
/* STORE: write the latest frame of every ID that sent something (one line per ID) every STORE_PERIOD_MS */
static void Store_Sample(void)
{
    static char buf[(MAX_CAN_IDS * LINE_MAX_LEN) + 1U];   /* v14: static, all lines collected, then written once */
    uint32_t    total  = 0U;
    uint32_t    lines  = 0U;
    uint32_t    lastTs = 0U, lastId = 0U;
    uint32_t    start;
    uint32_t    nIds   = g_canIds;
    CanRecord_t rec;
#if (SD_LOG_ENABLE != 0u)
    UINT        bw = 0U;
    FRESULT     fr;
#endif
    g_storeStartTick = g_msTick;
    uint32_t    pubN = 0U;                     /* v13.1: frames of this sample for the MQTT publish */
    for (uint32_t s = 0U; s < nIds; s++)
    {
        if (latestNew[s] == 0U)                /* this ID sent nothing in the last 5 s */
        {
            g_skipCount++;
            continue;
        }
        rec.ts_ms = latest[s].ts_ms;           /* copy the slot, then mark it used */
        rec.id    = latest[s].id;
        rec.ext   = latest[s].ext;
        rec.dlc   = latest[s].dlc;
        rec.cnt   = latest[s].cnt;
        for (uint8_t i = 0U; i < 8U; i++) { rec.data[i] = latest[s].data[i]; }
        latest[s].cnt = 0U;                    /* v14: count the next 5 s from zero */
        latestNew[s] = 0U;
        g_canPub[pubN] = rec;                  /* v13.1: keep a copy for the MQTT publish */
        pubN++;
        start  = total;                        /* v13: every line also goes to the console */
        total += format_line(&buf[total], &rec);
        buf[total] = '\0';
#if (CAN_CONSOLE_ROWS != 0u)
        con_str("CANROW ");
        con_str(&buf[start]);                  /* line already ends in \r\n */
#endif
        if (!canSdOk)                          /* CAN.CSV not open: the sample is not on the card */
        {
            g_sdLost++;
            total = start;                     /* drop it from the card buffer */
            continue;
        }
        lines++;
        lastTs = rec.ts_ms;
        lastId = rec.id;
    }
    g_canSampleIds = pubN;                     /* v14 */
    if (pubN != 0U)                            /* v13.1: hand the sample to mqtt_service() */
    {
        if (g_canPubPending != 0U)
        {
            g_can_pub_dropped++;               /* the previous one was never sent */
        }
        g_canPubN = pubN;
        g_canPubTime = g_storeStartTick;
        g_canPubPending = 1U;
    }
    if ((lines == 0U) || !canSdOk)
    {
        con_can_status();
        return;
    }
#if (SD_LOG_ENABLE != 0u)
    fr = f_write(&canFile, buf, (UINT)total, &bw);
    if ((fr != FR_OK) || (bw != total))
    {
        canSdOk = 0U;
        g_canSdFr = 99;                        /* write failed */
        con_status("SD CAN.CSV write failed, reopening every 2 s");
        con_can_status();
        return;
    }
    fr = f_sync(&canFile);                     /* make the lines permanent on the card */
    if (fr != FR_OK)
    {
        canSdOk = 0U;
        g_canSdFr = 98;                        /* sync failed */
        con_status("SD CAN.CSV sync failed, reopening every 2 s");
        con_can_status();
        return;
    }
#endif
    g_lastStoredTs = lastTs;
    g_lastStoredId = lastId;
    g_sampleCount += lines;
    con_can_status();
}
/* the debug register snapshot + mailbox polling of the CAN main.c loop (no SD access).
* Also called inside wait_tag() every ~1 ms while the SIM7600 is busy. */
static void can_poll_only(void)
{
    /* DBG: FlexCAN register snapshot (FlexCAN0 base 0x40304000) */
    g_iflag1 = *(volatile uint32_t *)0x40304030UL;
    g_esr1   = *(volatile uint32_t *)0x40304020UL;
    g_mcr    = *(volatile uint32_t *)0x40304000UL;
#if (CAN_USE_POLLING != 0)
    Can_Poll();                               /* keep the "latest frame" slots up to date */
#endif
}
/* one pass of the CAN main.c for(;;) loop body (TLM part replaced by the CANST line in Store_Sample).
* Called from the main loop and from imu_window() (~1000 times per GNSS poll). */
static void can_service(void)
{
    uint32_t elapsed;
    can_poll_only();
    if (g_sd_ok == 0u)                        /* the LOG.CSV code unmounted the card: CAN.CSV is gone too */
    {
        canSdOk = 0U;
    }
    /* STORE: countdown, and every 5 s write the latest frame of each ID */
    elapsed = g_msTick - g_canLastStore;
    g_nextStoreInMs = (elapsed < STORE_PERIOD_MS) ? (STORE_PERIOD_MS -
elapsed) : 0U;
    if (elapsed >= STORE_PERIOD_MS)
    {
        g_canLastStore = g_msTick;
        Store_Sample();
    }
#if (SD_LOG_ENABLE != 0u)
    /* If CAN.CSV failed (or is not open yet), try again every 2 s once the card is mounted */
    if (!canSdOk && (g_sd_ok != 0u) && ((g_msTick - g_canLastRetry) >= RETRY_PERIOD_MS))
    {
        g_canLastRetry = g_msTick;
        (void)f_close(&canFile);
        canSdOk = Can_FileOpen();
    }
#endif
}
#endif /* CAN_ENABLE */
/* =====================================================================
*                         MQTT over SIM7600
* ===================================================================== */
#if (MQTT_ENABLE != 0u)
/* Sends cmd and starts a fresh reply buffer. The answer is then waited for with wait_tag(). */
static void cmd_begin(uint8 *rx, uint32 *n, const char *cmd)
{
    *n = 0u;
    (void)rx_service(rx, n, REPLY_MAX);
    *n = 0u;
    tx_str(cmd, rx, n);
}
/* Waits until 'tag' shows up in the reply buffer (returns a pointer just after it), or until
* err1 / err2 shows up with at least one more character behind it, or until timeout_ms.
* Returns 0 on error or timeout. err1/err2 can be 0. The success tag is always checked first,
* so an error prefix that is also the start of the success tag (e.g. "+CMQTTPUB: 0,") is safe. */
/* v11.2 keep-alive while waiting (wait_tag steps are ~20 us, LOOPS_PER_MS steps ~1 ms) */
#define KA_IMU_STEPS      (5u * LOOPS_PER_MS)       /* IMU read every ~5 ms (sensor: one sample every 9.6 ms) */
#define KA_LINE_STEPS     (1000u * LOOPS_PER_MS)    /* GNSS line + IMU line every ~1 s */
#define KA_QUIET_STEPS    (20u * LOOPS_PER_MS)      /* no IMU read within ~20 ms of a received reply byte */
static const char *wait_tag(uint8 *rx, uint32 *n, const char *tag,
                            const char *err1, const char *err2, uint32 timeout_ms)
{
    uint32 total = timeout_ms * LOOPS_PER_MS;
    uint32 t;
    uint32 got;
    uint32 n_seen = *n;                    /* v11.2 */
    uint32 last_rx_t = 0u;                 /* v11.2: step of the last received reply byte */
    uint32 before;                         /* v11.2 */
    const char *p;
    const char *q;
    for (t = 0u; t < total; t++)
    {
        got = rx_service(rx, n, REPLY_MAX);
        if (*n != n_seen)                  /* v11.2: bytes read by con_putc() during a keep-alive line count too */
        {
            got = 1u;
        }
        if (got != 0u)
        {
            last_rx_t = t;
        }
        if ((got != 0u) || (t == 0u))
        {
            rx[*n] = 0u;
            p = find_tag((const char *)rx, *n, tag);
            if (p != (const char *)0)
            {
                return p;
            }
            if (err1 != (const char *)0)
            {
                q = find_tag((const char *)rx, *n, err1);
                if ((q != (const char *)0) && ((uint32)(q - (const char *)rx) < *n))
                {
                    return (const char *)0;
                }
            }
            if (err2 != (const char *)0)
            {
                q = find_tag((const char *)rx, *n, err2);
                if ((q != (const char *)0) && ((uint32)(q - (const char *)rx) < *n))
                {
                    return (const char *)0;
                }
            }
        }
        n_seen = *n;
        /* v11.2 keep-alive: the board does not go silent while the module is busy */
        if ((t != 0u) && ((t % KA_LINE_STEPS) == 0u))
        {
            g_ka_rx = rx;                  /* keep reading the module while printing */
            g_ka_n  = n;
            con_report();                  /* last GNSS values, same line as the main loop */
            con_imu_line();
            g_ka_rx = (uint8 *)0;
        }
        if ((g_imu_ok != 0u) && ((t % KA_IMU_STEPS) == 0u) && ((t - last_rx_t) > KA_QUIET_STEPS))
        {
            before = g_samples;
            imu_poll();
            if ((g_samples != before) && ((g_samples % TELEMETRY_SAMPLE_DIVIDER) == 0u))
            {
                g_ka_rx = rx;
                g_ka_n  = n;
                con_imu_frame();
                g_ka_rx = (uint8 *)0;
            }
        }
#if (CAN_ENABLE != 0u)
        if ((t % LOOPS_PER_MS) == 0u)      /* v13: CAN mailboxes read every ~1 ms, no SD write here */
        {
            can_poll_only();
        }
#endif
        delay_loop(WAIT_STEP);
    }
    return (const char *)0;
}
/* registration status: "+CREG: 0,1" or "+CREG: 0,5" (home / roaming) */
static uint32 reg_ok(const uint8 *rx, const char *tag, uint32 n)
{
    const char *p = find_tag((const char *)rx, n, tag);
    if (p == (const char *)0)
    {
        return 0u;
    }
    while ((*p != '\0') && (*p != ',') && (*p != '\r') && (*p != '\n'))
    {
        p++;
    }
    if (*p != ',')
    {
        return 0u;
    }
    p++;
    return ((*p == '1') || (*p == '5')) ? 1u : 0u;
}
static uint32 net_registered(uint8 *rx)
{
    uint32 n = do_cmd("AT+CGREG?\r", rx);
    if (reg_ok(rx, "+CGREG:", n) != 0u)
    {
        return 1u;
    }
    n = do_cmd("AT+CEREG?\r", rx);
    if (reg_ok(rx, "+CEREG:", n) != 0u)
    {
        return 1u;
    }
    n = do_cmd("AT+CREG?\r", rx);
    return reg_ok(rx, "+CREG:", n);
}
static void read_csq(uint8 *rx)
{
    uint32 n = do_cmd("AT+CSQ\r", rx);
    const char *p = find_tag((const char *)rx, n, "+CSQ:");
    if (p != (const char *)0)
    {
        while (*p == ' ')
        {
            p++;
        }
        g_csq = (uint32)parse_fixed(p, 0u);
    }
}
/* AT+CGPADDR=1 -> g_ip / g_pdp_ok. "0.0.0.0" or no answer means no mobile data. */
static void read_ip(uint8 *rx)
{
    uint32 n = do_cmd("AT+CGPADDR=1\r", rx);
    const char *p = find_tag((const char *)rx, n, "+CGPADDR: 1,");
    uint32 i = 0u;
    g_pdp_ok = 0u;
    g_ip[0] = '\0';
    if (p == (const char *)0)
    {
        return;
    }
    while ((*p == ' ') || (*p == '"'))
    {
        p++;
    }
    while ((*p != '\0') && (*p != '"') && (*p != '\r') && (*p != '\n') && (i < (sizeof(g_ip) - 1u)))
    {
        g_ip[i] = *p;
        i++;
        p++;
    }
    g_ip[i] = '\0';
    if ((i > 0u) && (find_tag(g_ip, i, "0.0.0.0") == (const char *)0))
    {
        g_pdp_ok = 1u;
    }
}
/* "NET sim=READY csq=18 reg=1 pdp=1 ip=10.x.x.x"  (read by pipeline_dashboard.py, lights 3-6) */
static void con_net_line(void)
{
    con_str("NET sim=");
    con_str((g_sim_ready != 0u) ? "READY" : "NOT_READY");
    con_kv_u32("csq", g_csq);
    con_kv_u32("reg", g_net_reg);
    con_kv_u32("pdp", g_pdp_ok);
    if (g_pdp_ok != 0u)
    {
        con_str(" ip=");
        con_str(g_ip);
    }
    con_str("\r\n");
}
/* "MQTT state=CONNECTED broker=... pub_ok=3 pub_err=0 last=0 lost=0"  (light 7) */
static void con_mqtt_line(const char *state)
{
    con_str("MQTT state=");
    con_str(state);
    con_str(" broker=" MQTT_BROKER_URL);
    con_kv_u32("pub_ok", g_mqtt_pubs);
    con_kv_u32("pub_err", g_mqtt_pub_errors);
    con_kv_u32("last", g_mqtt_last_res);
    con_kv_u32("lost", g_mqtt_lost);
    con_str("\r\n");
}
/* "# reply: ..." = the module's raw answer, CR/LF shown as spaces. Printed when an MQTT step fails,
* so the console shows the exact error code (e.g. +CMQTTCONNECT: 0,32). */
static void con_reply(const uint8 *rx, uint32 n)
{
    uint32 i;
    con_str("# reply:");
    if (n == 0u)
    {
        con_str(" (nothing - the module did not answer in time)");
    }
    for (i = 0u; (i < n) && (i < (REPLY_MAX - 1u)); i++)
    {
        char c = (char)rx[i];
        con_putc(((c == '\r') || (c == '\n')) ? ' ' : c);
    }
    con_str("\r\n");
}
/* tears down any old client; errors are expected and ignored */
static void mqtt_cleanup(uint8 *rx)
{
    uint32 n;
    cmd_begin(rx, &n, "AT+CMQTTDISC=0,12\r");
    (void)wait_tag(rx, &n, "+CMQTTDISC: 0,", "ERROR", (const char *)0, 4000u);
    cmd_begin(rx, &n, "AT+CMQTTREL=0\r");
    (void)wait_tag(rx, &n, "OK", "ERROR", (const char *)0, 2000u);
    cmd_begin(rx, &n, "AT+CMQTTSTOP\r");
    (void)wait_tag(rx, &n, "+CMQTTSTOP:", "ERROR", (const char *)0, 5000u);
}
/* returns 1 when the broker connection is up (g_mqtt_state = 3) */
static uint32 mqtt_connect(uint8 *rx)
{
    uint32 n;
    uint32 i;
    uint32 ok = 0u;
    uint32 acq;                            /* v13.2 */
    g_mqtt_state = 1u;
    n = do_cmd("AT+CPIN?\r", rx);
    if (find_tag((const char *)rx, n, "READY") == (const char *)0)
    {
        g_sim_ready = 0u;
        g_mqtt_state = 0u;
        g_mqtt_fail_step = 1u;             /* v13.4 */
        publish(g_mqtt_reply, rx, n);
        con_status("MQTT SIM not ready (check SIM card)");
        con_net_line();
        con_mqtt_line("DOWN");
        return 0u;
    }
    g_sim_ready = 1u;
    for (i = 0u; i < MQTT_REG_TRIES; i++)
    {
        if (net_registered(rx) != 0u)
        {
            ok = 1u;
            break;
        }
        delay_loop(DELAY_1S);
    }
    if (ok == 0u)
    {
        g_net_reg = 0u;
        g_mqtt_state = 0u;
        g_mqtt_fail_step = 2u;             /* v13.4 */
        read_csq(rx);
        con_status("MQTT not registered on the network");
        con_net_line();
        con_mqtt_line("DOWN");
        return 0u;
    }
    g_net_reg = 1u;
    read_csq(rx);
    (void)do_cmd("AT+CGDCONT=1,\"IP\",\"" MQTT_APN "\"\r", rx);   /* APN; an error here is not fatal */
    read_ip(rx);
    con_net_line();
    g_mqtt_state = 2u;
    con_mqtt_line("CONNECTING");
    mqtt_cleanup(rx);
    cmd_begin(rx, &n, "AT+CMQTTSTART\r");
    if ((wait_tag(rx, &n, "+CMQTTSTART: 0", "ERROR", "+CMQTTSTART: 2", 15000u) == (const char *)0) &&
        (find_tag((const char *)rx, n, "+CMQTTSTART: 23") == (const char
*)0))   /* 23 = already started: fine */
    {
        con_status("MQTT start failed");
        con_reply(rx, n);
        g_mqtt_fail_step = 3u;             /* v13.4 */
        publish(g_mqtt_reply, rx, n);
        g_mqtt_state = 0u;
        con_mqtt_line("DOWN");
        return 0u;
    }
    cmd_begin(rx, &n, "AT+CMQTTACCQ=0,\"" MQTT_CLIENT_ID "\"\r");
    acq = (wait_tag(rx, &n, "OK", "ERROR", (const char *)0, 3000u) != (const char *)0) ? 1u : 0u;
    if (acq == 0u)
    {
        /* v13.2: client 0 is still held by the module from the previous run (the MCU was reset or
        * re-flashed but the SIM7600 kept its MQTT session). Release it with longer waits, start the
        * MQTT service again and try the acquire once more. */
        con_status("MQTT client 0 still held by the module, releasing it and retrying");
        cmd_begin(rx, &n, "AT+CMQTTDISC=0,12\r");
        (void)wait_tag(rx, &n, "+CMQTTDISC: 0,", "ERROR", (const char *)0, 15000u);
        cmd_begin(rx, &n, "AT+CMQTTREL=0\r");
        (void)wait_tag(rx, &n, "OK", "ERROR", (const char *)0, 3000u);
        cmd_begin(rx, &n, "AT+CMQTTSTOP\r");
        (void)wait_tag(rx, &n, "+CMQTTSTOP:", "ERROR", (const char *)0, 10000u);
        cmd_begin(rx, &n, "AT+CMQTTSTART\r");
        (void)wait_tag(rx, &n, "+CMQTTSTART:", "ERROR", (const char *)0, 15000u);
        cmd_begin(rx, &n, "AT+CMQTTACCQ=0,\"" MQTT_CLIENT_ID "\"\r");
        acq = (wait_tag(rx, &n, "OK", "ERROR", (const char *)0, 3000u) != (const char *)0) ? 1u : 0u;
    }
    if (acq == 0u)
    {
        con_status("MQTT client acquire failed");
        con_reply(rx, n);
        g_mqtt_fail_step = 4u;             /* v13.4 */
        publish(g_mqtt_reply, rx, n);
        g_mqtt_state = 0u;
        con_mqtt_line("DOWN");
        return 0u;
    }
    cmd_begin(rx, &n, "AT+CMQTTCONNECT=0,\"" MQTT_BROKER_URL "\",60,1" MQTT_USERPASS "\r");
    if (wait_tag(rx, &n, "+CMQTTCONNECT: 0,0", "+CMQTTCONNECT: 0,", "ERROR", 30000u) == (const char *)0)
    {
        con_status("MQTT broker connect failed (check URL / APN / signal)");
        con_reply(rx, n);
        g_mqtt_fail_step = 5u;             /* v13.4 */
        publish(g_mqtt_reply, rx, n);
        {
            const char *c = find_tag((const char *)rx, n, "+CMQTTCONNECT: 0,");
            g_mqtt_connect_code = (c != (const char *)0) ? (uint32)parse_fixed(c, 0u) : 0xFFu;
        }
        g_mqtt_state = 0u;
        con_mqtt_line("DOWN");
        return 0u;
    }
    g_mqtt_state = 3u;
    g_mqtt_connects++;
    g_mqtt_fail_step = 0u;                 /* v13.4 */
    g_mqtt_connect_code = 0u;
    g_mqtt_fail_streak = 0u;
    con_status("MQTT connected");
    con_mqtt_line("CONNECTED");
    return 1u;
}
/* AT+CMQTTTOPIC / AT+CMQTTPAYLOAD: send the length, wait for '>', send the data, wait for OK */
static uint32 mqtt_put(uint8 *rx, const char *what, const char *data, uint32 len)
{
    char cmd[40];
    sb_t s;
    uint32 n;
    sb_init(&s, cmd, sizeof(cmd));
    sb_str(&s, "AT+CMQTT");
    sb_str(&s, what);
    sb_str(&s, "=0,");
    sb_u32w(&s, len, 1u);
    sb_str(&s, "\r");
    cmd_begin(rx, &n, cmd);
    if (wait_tag(rx, &n, ">", "ERROR", (const char *)0, 3000u) == (const char *)0)
    {
        return 0u;
    }
    tx_str(data, rx, &n);
    if (wait_tag(rx, &n, "OK", "ERROR", (const char *)0, 3000u) == (const char *)0)
    {
        return 0u;
    }
    return 1u;
}
/* (days_in_month() and sb_datetime() are defined above the MQTT block) */
/* GNSS UTC time as seconds since midnight */
static uint32 gnss_sod(void)
{
    return ((g_time_hhmmss / 10000u) * 3600u) +
          (((g_time_hhmmss / 100u) % 100u) * 60u) +
          (g_time_hhmmss % 100u);
}
/*
{"dev":"s32k312-01","poll":123,"fix":1,"utc":"2026-12-02T05:23:41Z","ist":"2026 -12-02T10:53:41+05:30",
* "lat":12.971600,"lon":77.594600,"alt_m":920.0,"speed_kmh":0.0,"course_deg":0.00 ,"hdop":0.8,
*  "upd":0,"last_update":"2026-12-02T05:23:41Z"}
* lat/lon: 6 decimals, alt: metres (1 decimal), spd: km/h (1 decimal), hdop: 1 decimal,
* upd: polls since the last valid fix, polls: poll counter.
* Without a fix the last known values are sent (zeros if there never was one) with fix:0. */
static uint32 build_json(char *out, uint32 max)
{
    sb_t s;
    uint32 y  = 2000u + (g_date_ddmmyy % 100u);
    uint32 mo = (g_date_ddmmyy / 100u) % 100u;
    uint32 dd = g_date_ddmmyy / 10000u;
    uint32 hh = g_time_hhmmss / 10000u;
    uint32 mi = (g_time_hhmmss / 100u) % 100u;
    uint32 ss = g_time_hhmmss % 100u;
    uint32 iy;
    uint32 imo;
    uint32 idd;
    uint32 ihh;
    uint32 imi;
    uint32 upd;
    int32 lat6;
    int32 lon6;
    int32 spd10;
    if (g_date_ddmmyy == 0u)               /* never had a UTC date: send the epoch, fix:0 tells it is not valid */
    {
        y = 1970u; mo = 1u; dd = 1u; hh = 0u; mi = 0u; ss = 0u;
    }
    /* IST = UTC + 5 h 30 min, with day / month / year roll-over */
    iy = y; imo = mo; idd = dd; ihh = hh + 5u; imi = mi + 30u;
    if (imi >= 60u)
    {
        imi -= 60u;
        ihh++;
    }
    if (ihh >= 24u)
    {
        ihh -= 24u;
        idd++;
        if (idd > days_in_month(iy, imo))
        {
            idd = 1u;
            imo++;
            if (imo > 12u)
            {
                imo = 1u;
                iy++;
            }
        }
    }
    /* e7 -> 6 decimals, rounded */
    lat6 = (g_lat_e7 >= 0) ? ((g_lat_e7 + 5) / 10) : -(((-g_lat_e7) + 5) / 10);
    lon6 = (g_lon_e7 >= 0) ? ((g_lon_e7 + 5) / 10) : -(((-g_lon_e7) + 5) / 10);
    spd10 = (g_speed_kmh_x100 + 5) / 10;
    if (spd10 < 0)
    {
        spd10 = 0;
    }
    upd = (g_gnss_fix != 0u) ? 0u : (g_poll_count - g_last_fix_poll);
    sb_init(&s, out, max);
    sb_str(&s, "{\"dev\":\"" MQTT_DEVICE_ID "\",\"poll\":");
    sb_u32w(&s, g_poll_count, 1u);
    sb_str(&s, ",\"fix\":");
    sb_u32w(&s, (g_gnss_fix != 0u) ? 1u : 0u, 1u);
    sb_str(&s, ",\"utc\":\"");
    sb_datetime(&s, y, mo, dd, hh, mi, ss);
    sb_str(&s, "Z\",\"ist\":\"");
    sb_datetime(&s, iy, imo, idd, ihh, imi, ss);
    sb_str(&s, "+05:30\",\"lat\":");
    sb_fixed(&s, lat6, 1000000u);
    sb_str(&s, ",\"lon\":");
    sb_fixed(&s, lon6, 1000000u);
    sb_str(&s, ",\"alt_m\":");
    sb_fixed(&s, g_alt_dm, 10u);
    sb_str(&s, ",\"speed_kmh\":");
    sb_fixed(&s, spd10, 10u);
    sb_str(&s, ",\"course_deg\":");
    sb_fixed(&s, g_course_x100, 100u);
    sb_str(&s, ",\"hdop\":");
    sb_fixed(&s, g_hdop_x10, 10u);
    sb_str(&s, ",\"upd\":");
    sb_u32w(&s, upd, 1u);
    sb_str(&s, ",\"last_update\":\"");      /* date/time only change on a valid fix, so this is the last fix time */
    sb_datetime(&s, y, mo, dd, hh, mi, ss);
    sb_str(&s, "Z\"");
    sb_imu_json(&s);                        /* v9: IMU fields */
    sb_str(&s, "}");
    return s.n;
}
#if ((CAN_ENABLE != 0u) && (MQTT_CAN_ENABLE != 0u))
/* v13.1: CAN JSON, same shape the dashboard already reads (CANJSON / "frames"):
* v14: every ID of the sample, plus "cnt" per frame, "ids", "n" and "more":
*
{"dev":"EV-001","type":"can","poll":266,"time_ms":257557,"utc":"2026-12-09T12:3 9:55Z","ids":23,
*  "frames":[{"ts_ms":257100,"id":"400","dlc":8,"cnt":50,"data":"3C 00 00 00 00 00 00 00"},
* {"ts_ms":257480,"id":"18FEF100","dlc":8,"cnt":5,"data":"..."},...],"n":23,"more ":0}
* utc = GNSS UTC when there is a fix, "" without one. ts_ms / time_ms = board clock (g_msTick).
* id: 3 hex digits = 11-bit ID, 8 hex digits = 29-bit ID. cnt = frames of that ID in the 5 s window.
* ids = different IDs seen since start-up, n = frames in this message,
* more = frames left out because CAN_JSON_MAX was full (should stay 0). */
static char g_can_payload[CAN_JSON_MAX];      /* v14: was MQTT_JSON_MAX (512) */
volatile uint32_t g_can_json_cut = 0U;        /* v14: frames left out of a CAN JSON so far */
static void sb_hex(sb_t *s, uint32_t v, uint8_t digits)
{
    char t[12];
    char *e = put_hex(t, v, digits);
    *e = '\0';
    sb_str(s, t);
}
static uint32 build_can_json(char *out, uint32 max)
{
    sb_t s;
    uint32 i;
    uint32 b;
    uint32 more = 0u;
    sb_init(&s, out, max);
    sb_str(&s, "{\"dev\":\"" MQTT_DEVICE_ID "\",\"type\":\"can\",\"poll\":");
    sb_u32w(&s, g_poll_count, 1u);
    sb_str(&s, ",\"time_ms\":");
    sb_u32w(&s, g_canPubTime, 1u);
    sb_str(&s, ",\"utc\":\"");
    if ((g_gnss_fix != 0u) && (g_date_ddmmyy != 0u))
    {
        sb_datetime(&s, 2000u + (g_date_ddmmyy % 100u), (g_date_ddmmyy / 100u) % 100u, g_date_ddmmyy / 10000u,
                    g_time_hhmmss / 10000u, (g_time_hhmmss / 100u) % 100u, g_time_hhmmss % 100u);
        sb_putc(&s, 'Z');
    }
    sb_str(&s, "\",\"ids\":");
    sb_u32w(&s, g_canIds, 1u);
    sb_str(&s, ",\"frames\":[");
    for (i = 0u; i < g_canPubN; i++)
    {
        const CanRecord_t *r = &g_canPub[i];
        if ((s.max - s.n) < 140u)              /* v14: no room for one more frame + the closing text */
        {
            more = g_canPubN - i;
            g_can_json_cut += more;
            break;
        }
        if (i != 0u)
        {
            sb_putc(&s, ',');
        }
        sb_str(&s, "{\"ts_ms\":");
        sb_u32w(&s, r->ts_ms, 1u);
        sb_str(&s, ",\"id\":\"");
        sb_hex(&s, r->id, (r->ext != 0U) ? 8U : 3U);
        sb_str(&s, "\",\"dlc\":");
        sb_u32w(&s, r->dlc, 1u);
        sb_str(&s, ",\"cnt\":");
        sb_u32w(&s, r->cnt, 1u);
        sb_str(&s, ",\"data\":\"");
        for (b = 0u; b < r->dlc; b++)
        {
            if (b != 0u)
            {
                sb_putc(&s, ' ');
            }
            sb_hex(&s, r->data[b], 2U);
        }
        sb_str(&s, "\"}");
    }
    sb_str(&s, "],\"n\":");
    sb_u32w(&s, g_canPubN - more, 1u);
    sb_str(&s, ",\"more\":");
    sb_u32w(&s, more, 1u);
    sb_str(&s, "}");
    return s.n;
}
/* same AT steps as mqtt_publish(), on MQTT_CAN_TOPIC */
static uint32 mqtt_publish_can(uint8 *rx)
{
    uint32 n;
    uint32 len = build_can_json(g_can_payload, sizeof(g_can_payload));
    con_str("CANJSON ");                   /* the dashboard shows this as "board (before sending)" */
    con_str(g_can_payload);
    con_str("\r\n");
    if (mqtt_put(rx, "TOPIC", MQTT_CAN_TOPIC, (uint32)(sizeof(MQTT_CAN_TOPIC) - 1u)) == 0u)
    {
        return 0u;
    }
    if (mqtt_put(rx, "PAYLOAD", g_can_payload, len) == 0u)
    {
        return 0u;
    }
    cmd_begin(rx, &n, "AT+CMQTTPUB=0," MQTT_QOS ",60\r");
    if (wait_tag(rx, &n, "+CMQTTPUB: 0,0", "+CMQTTPUB: 0,", "ERROR", 15000u) == (const char *)0)
    {
        return 0u;
    }
    return 1u;
}
#endif /* CAN + MQTT_CAN */
#if (MQTT_IMU_ENABLE != 0u)
/* v13.5: IMU JSON on its own topic, sent with or without a GNSS fix:
* {"dev":"EV-001","type":"imu","poll":266,"seq":1234,"ok":1,"status":0,
*
"ax":20,"ay":-6,"az":1005,"gx":700,"gy":-1000,"gz":-200,"acc_unit":"mg","gyro_u nit":"mdps"}
* ax..az in mg, gx..gz in mdps (same values as the "IMU" console line and the telemetry JSON). */
static char   g_imu_payload[MQTT_JSON_MAX];
static uint32 g_last_imu_pub_poll;
volatile uint32 g_imu_pubs;               /* IMU messages published OK  */
volatile uint32 g_imu_pub_errors;         /* IMU publishes that failed  */
static uint32 build_imu_json(char *out, uint32 max)
{
    sb_t s;
    sb_init(&s, out, max);
    sb_str(&s, "{\"dev\":\"" MQTT_DEVICE_ID "\",\"type\":\"imu\",\"poll\":");
    sb_u32w(&s, g_poll_count, 1u);
    sb_str(&s, ",\"seq\":");
    sb_u32w(&s, g_samples, 1u);
    sb_str(&s, ",\"ok\":");
    sb_u32w(&s, g_imu_ok, 1u);
    sb_str(&s, ",\"status\":");
    sb_u32w(&s, (uint32)g_status, 1u);
    sb_str(&s, ",\"ax\":");
    sb_i32(&s, imu_accel_mg(0u));
    sb_str(&s, ",\"ay\":");
    sb_i32(&s, imu_accel_mg(1u));
    sb_str(&s, ",\"az\":");
    sb_i32(&s, imu_accel_mg(2u));
    sb_str(&s, ",\"gx\":");
    sb_i32(&s, imu_gyro_mdps(0u));
    sb_str(&s, ",\"gy\":");
    sb_i32(&s, imu_gyro_mdps(1u));
    sb_str(&s, ",\"gz\":");
    sb_i32(&s, imu_gyro_mdps(2u));
    sb_str(&s, ",\"acc_unit\":\"mg\",\"gyro_unit\":\"mdps\"}");
    return s.n;
}
/* same AT steps as mqtt_publish(), on MQTT_IMU_TOPIC */
static uint32 mqtt_publish_imu(uint8 *rx)
{
    uint32 n;
    uint32 len = build_imu_json(g_imu_payload, sizeof(g_imu_payload));
    con_str("IMUJSON ");                   /* the dashboard reads this line */
    con_str(g_imu_payload);
    con_str("\r\n");
    if (mqtt_put(rx, "TOPIC", MQTT_IMU_TOPIC, (uint32)(sizeof(MQTT_IMU_TOPIC) - 1u)) == 0u)
    {
        return 0u;
    }
    if (mqtt_put(rx, "PAYLOAD", g_imu_payload, len) == 0u)
    {
        return 0u;
    }
    cmd_begin(rx, &n, "AT+CMQTTPUB=0," MQTT_QOS ",60\r");
    if (wait_tag(rx, &n, "+CMQTTPUB: 0,0", "+CMQTTPUB: 0,", "ERROR", 15000u) == (const char *)0)
    {
        return 0u;
    }
    return 1u;
}
#endif /* MQTT_IMU_ENABLE */
static uint32 mqtt_publish(uint8 *rx)
{
    uint32 n;
    uint32 len = build_json(g_payload, sizeof(g_payload));
    con_str("JSON ");                     /* pipeline_dashboard.py shows this as "board (before sending)" */
    con_str(g_payload);
    con_str("\r\n");
    if (mqtt_put(rx, "TOPIC", MQTT_TOPIC, (uint32)(sizeof(MQTT_TOPIC) - 1u)) == 0u)
    {
        return 0u;
    }
    if (mqtt_put(rx, "PAYLOAD", g_payload, len) == 0u)
    {
        return 0u;
    }
    cmd_begin(rx, &n, "AT+CMQTTPUB=0," MQTT_QOS ",60\r");
    if (wait_tag(rx, &n, "+CMQTTPUB: 0,0", "+CMQTTPUB: 0,", "ERROR", 15000u) == (const char *)0)
    {
        return 0u;
    }
    return 1u;
}
/* 1 when MQTT_PUBLISH_PERIOD_S seconds have passed since the last publish.
* With a fix the GNSS UTC clock is the time base (no drift from AT command timing);
* without a fix the poll counter is (one poll is about 1 s). */
static uint32 publish_due(void)
{
    uint32 diff;
    if (g_gnss_fix != 0u)
    {
        if (g_pub_have_sod == 0u)
        {
            return 1u;
        }
        diff = (gnss_sod() + 86400u - g_last_pub_sod) % 86400u;
        return (diff >= MQTT_PUBLISH_PERIOD_S) ? 1u : 0u;
    }
    return ((g_poll_count - g_last_pub_poll) >= MQTT_PUBLISH_PERIOD_S) ? 1u : 0u;
}
/* called once per poll from the main loop */
static void mqtt_service(uint8 *rx)
{
    if ((g_mqtt_state == 3u) && ((g_poll_count % MQTT_NET_REPORT_POLLS) == 0u))
    {
        read_csq(rx);                      /* keep the dashboard's network lights fresh */
        read_ip(rx);
        con_net_line();
    }
    if (g_mqtt_state != 3u)
    {
        if (g_poll_count < g_mqtt_next_try)
        {
            return;
        }
        if (mqtt_connect(rx) == 0u)
        {
            g_mqtt_connect_errors++;
            g_mqtt_next_try = g_poll_count + MQTT_RETRY_POLLS;
            return;
        }
    }
#if ((CAN_ENABLE != 0u) && (MQTT_CAN_ENABLE != 0u))
    /* v13.1: CAN sample waiting? Publish it now (does not need a GNSS fix) */
    if (g_canPubPending != 0U)
    {
        g_canPubPending = 0U;
        if (mqtt_publish_can(rx) != 0u)
        {
            g_can_pubs++;
            g_mqtt_fail_streak = 0u;           /* v13.3: a good CAN publish proves the link is up */
            con_str("PUBCAN");
            con_kv_u32("poll", g_poll_count);
            con_str(" res=0\r\n");
        }
        else
        {
            g_can_pub_errors++;
            g_mqtt_fail_streak++;              /* a dead link shows up here too */
            con_str("PUBCAN");
            con_kv_u32("poll", g_poll_count);
            con_str(" res=1\r\n");
            if (g_mqtt_fail_streak >= MQTT_FAIL_LIMIT)
            {
                g_mqtt_state = 0u;             /* same reconnect as a failed GNSS publish */
                g_mqtt_next_try = g_poll_count;
                g_mqtt_lost++;
                con_mqtt_line("DOWN");
                return;
            }
        }
    }
#endif
#if (MQTT_IMU_ENABLE != 0u)
    /* v13.5: IMU every MQTT_PUBLISH_PERIOD_S polls (~5 s), does not need a GNSS fix */
    if ((g_poll_count - g_last_imu_pub_poll) >= MQTT_PUBLISH_PERIOD_S)
    {
        g_last_imu_pub_poll = g_poll_count;
        if (mqtt_publish_imu(rx) != 0u)
        {
            g_imu_pubs++;
            g_mqtt_fail_streak = 0u;
            con_str("PUBIMU");
            con_kv_u32("poll", g_poll_count);
            con_str(" res=0\r\n");
        }
        else
        {
            g_imu_pub_errors++;
            g_mqtt_fail_streak++;
            con_str("PUBIMU");
            con_kv_u32("poll", g_poll_count);
            con_str(" res=1\r\n");
            if (g_mqtt_fail_streak >= MQTT_FAIL_LIMIT)
            {
                g_mqtt_state = 0u;             /* same reconnect as a failed GNSS publish */
                g_mqtt_next_try = g_poll_count;
                g_mqtt_lost++;
                con_mqtt_line("DOWN");
                return;
            }
        }
    }
#endif
    if ((MQTT_PUBLISH_WITHOUT_FIX == 0u) && (g_gnss_fix == 0u))
    {
        return;                            /* connected, but wait for a position */
    }
    if (publish_due() == 0u)
    {
        return;
    }
    g_last_pub_poll = g_poll_count;
    if (g_gnss_fix != 0u)
    {
        g_last_pub_sod = gnss_sod();
        g_pub_have_sod = 1u;
    }
    if (mqtt_publish(rx) != 0u)
    {
        g_mqtt_pubs++;
        g_mqtt_fail_streak = 0u;
        g_mqtt_last_res = 0u;
        con_str("PUB");
        con_kv_u32("poll", g_poll_count);
        con_str(" res=0\r\n");
        con_mqtt_line("CONNECTED");
    }
    else
    {
        g_mqtt_pub_errors++;
        g_mqtt_fail_streak++;
        g_mqtt_last_res = 1u;
        con_str("PUB");
        con_kv_u32("poll", g_poll_count);
        con_str(" res=1\r\n");
        if (g_mqtt_fail_streak >= MQTT_FAIL_LIMIT)
        {
            g_mqtt_state = 0u;             /* reconnect from scratch at the next tick */
            g_mqtt_next_try = g_poll_count;
            g_mqtt_lost++;
            con_mqtt_line("DOWN");
        }
        else
        {
            con_mqtt_line("CONNECTED");
        }
    }
}
#endif /* MQTT_ENABLE */
int main(void)
{
    static uint8 rx[REPLY_MAX];
    uint32 n;
    g_uart_stage = 0u;
    /* 1. Clock initialization (+ OsIf, needed by the LPSPI sync driver) */
    Clock_Ip_Init(&Clock_Ip_aClockConfig[0]);
    OsIf_Init(NULL_PTR);
    /* 2. Physical pin initialization (UART pins + LPSPI1 pins PTB14..PTB17) */
    Siul2_Port_Ip_Init(PORT_PIN_COUNT, PORT_PIN_CONFIG);
#if (CAN_ENABLE != 0u)
    /* 2b. v13: 1 ms tick for the CAN logger (g_msTick), as in the CAN main.c */
    SysTick_Setup_1ms();
#if (CAN_INTCTRL_INIT != 0u)
    (void)IntCtrl_Ip_Init(&IntCtrlConfig_0);
#endif
#endif
    /* 3. UARTs: LPUART2 = SIM7600, LPUART3 = console (USB-UART TTL) */
    Lpuart_Uart_Ip_Init(UART_INSTANCE, &Lpuart_Uart_Ip_xHwConfigPB_2);
    LPUART2_CTRL |= (CTRL_TE | CTRL_RE);
    Lpuart_Uart_Ip_Init(CONSOLE_INSTANCE, &Lpuart_Uart_Ip_xHwConfigPB_3);
    LPUART3_CTRL |= CTRL_TE;               /* console only transmits */
    g_uart_stage = 1u;
    con_status("SIM7600 GNSS + MQTT + IMU + SD + CAN v13 start");   /* v13: text only */
    /* 3b. v12: LPSPI2 for the SD card (FatFs mounts the card at the first log row) */
#if ((SD_LOG_ENABLE != 0u) && (SD_SPI_INIT_IN_MAIN != 0u))
    g_sd_spi_ret = (uint32)Lpspi_Ip_Init(SD_SPI_PHY_CONFIG);
    if (g_sd_spi_ret != (uint32)LPSPI_IP_STATUS_SUCCESS)
    {
        con_status("SD LPSPI2 init failed (see g_sd_spi_ret), SD log will keep retrying");
    }
#endif
#if (SD_LOG_ENABLE != 0u)
    sd_port_spi_init();                    /* v13.6: LPSPI2 registers for the SD driver + CS (PTA15) high */
#endif
    /* 4. LPSPI1 + IMU (the IMU main.c start-up). A failure only disables the IMU. */
    g_imu_ok = (uint32)imu_setup();
    con_status((g_imu_ok != 0u) ? "IMU OK (WHO_AM_I 0x6B, configured)"
                                : "IMU not found (see g_status / g_spi_ret), GNSS/MQTT continue");
    con_imu_line();
#if (CAN_ENABLE != 0u)
    /* 4b. v13: FlexCAN0 (CAN logger). CAN.CSV is opened once LOG.CSV has mounted the card. */
    Can_Start();
    con_str("# CAN init=");
    con_i32((int32)g_canInitSt);
    con_str(" start=");
    con_i32((int32)g_canStartSt);
    con_str(" mbs=");                      /* v14: RX mailboxes that work, should be NUM_RX_MB */
    con_u32(g_canMbOk);
    con_putc('/');
    con_u32(NUM_RX_MB);
    con_str((g_canStartSt == 0) ? " (OK)\r\n" : " (failed, see g_canInitSt / g_canStartSt)\r\n");
    if (g_canMbOk < NUM_RX_MB)
    {
        con_status("CAN some RX mailboxes failed (see g_canMbFail): lower NUM_RX_MB or enable more MBs in FlexCAN_Config0");
    }
    g_canLastStore = g_msTick;             /* STORE: the 5 s clock starts here */
    g_canLastRetry = g_msTick;
#endif
    /* 5. SIM7600 */
    con_status("waiting for module OK");
    g_uart_ok_found = wait_for_ok(rx, AT_RETRIES);
    if (g_uart_ok_found == 0u)
    {
        /* v11.1: do not give up. Keep sending AT once per poll (IMU and the GNSS line keep running)
        * and start GNSS as soon as the module answers, e.g. when it boots slower than the MCU. */
        g_uart_stage = 9u;
        con_status("module not answering AT yet (stage 9), retrying every poll. Check wiring, power, baud.");
        while (g_uart_ok_found == 0u)
        {
            g_poll_count++;
            con_report();                  /* GNSS line with fix=0 stage=9, so the dashboard always gets GNSS lines */
            con_imu_line();
            log_service();                 /* v12: CSV row to the console and the SD card every 5 polls */
            imu_window();
            g_uart_ok_found = wait_for_ok(rx, 1u);
        }
    }
    g_uart_stage = 2u;
    con_status("module OK");
    (void)do_cmd("ATE0\r", rx);            /* echo off: shorter replies */
    gnss_apply_mode(rx);                   /* read (and if needed set) the constellations */
    if (g_module_resets != 0u)
    {
        con_status("constellation mode changed, module was rebooted");
    }
    gnss_check_start(rx);
    con_status("GNSS polling started");
    for (;;)
    {
        /* position, exactly as before */
        n = do_cmd("AT+CGPSINFO\r", rx);
        publish(g_cgpsinfo, rx, n);
        parse_cgpsinfo(rx, n);
        /* fix quality: 2D/3D, satellites per system, DOP */
        n = do_cmd("AT+CGNSSINFO\r", rx);
        publish(g_cgnssinfo, rx, n);
        parse_cgnssinfo(rx, n);
        g_poll_count++;
        if ((g_poll_count % GNSS_RECHECK_POLLS) == 0u)
        {
            gnss_check_start(rx);
        }
        g_uart_stage = 3u;
        con_report();                      /* one GNSS line to the laptop */
        con_imu_line();                    /* one IMU line to the laptop */
#if (MQTT_ENABLE != 0u)
        mqtt_service(rx);                  /* connect if needed, publish the JSON every few polls */
#endif
        log_service();                     /* v12: CSV row to the console and the SD card every 5 polls */
#if (CAN_ENABLE != 0u)
        can_service();                     /* v13: CAN mailboxes + 5 s store to CAN.CSV */
#endif
        imu_window();                      /* was delay_loop(DELAY_1S); same ~1 s, IMU read during it */
    }
}




