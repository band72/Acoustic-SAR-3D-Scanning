-- ============================================================================
-- TI mmWave Studio script: AWR2243BOOST + DCA1000EVM, 100 ft bench test
-- Purpose: measure the range to a corner reflector at 25, 50 and 100 ft.
-- Status:  NOT YET RUN ON HARDWARE. The settings follow TI's documents and
--          examples; check every "ok" line in the output on the first run.
--
-- Before running:
--   1. On the DCA1000EVM, set switch SW2.3 to 4-lane capture (1243_MODE).
--   2. Set the PC's Ethernet address to 192.168.33.30.
--   3. Edit the four settings below.
-- Then read the capture with code/python/radar_range.py, which takes the
-- profile values from this file. Keep them as plain "NAME = number" lines.
-- ============================================================================

COM_PORT = 4                      -- XDS110 "Application/User UART" in Device Manager
FW_PATH = "C:\\ti\\mmwave_dfp_02_02_04_00\\rf_eval\\rf_eval_firmware"
SAVE_PATH = "C:\\radar_data\\bench_50ft.bin"   -- the folder must exist; use a new name per capture
USE_TX = 0                        -- one transmitter is enough for range

-- Chirp profile
START_GHZ = 77.0
SLOPE_MHZ_US = 35.003             -- 725 steps of the chip's 48.28 kHz/us
IDLE_US = 100.0
ADC_START_US = 6.0
RAMP_END_US = 98.0                -- ends at 80.43 GHz; TI errata ANA#53 advises 80.5 at most
ADC_SAMPLES = 900                 -- 90 us sampled, 3.15 GHz, 4.8 cm resolution
SAMPLE_KSPS = 10000               -- 42.8 m (140 ft) maximum range; 100 ft sits at 71%
RX_GAIN_DB = 30

-- Capture: 40 frames of 64 chirps in 4 seconds, about 37 MB
FRAMES = 40
CHIRPS = 64
FRAME_MS = 100.0

local function ok(name, code)
  if code ~= 0 then error(name .. " failed with code " .. tostring(code)) end
  print("ok  " .. name)
end

ar1.FullReset()
ok("SOPControl", ar1.SOPControl(2))
RSTD.Sleep(1000)
ok("Connect", ar1.Connect(COM_PORT, 921600, 1000))
RSTD.Sleep(1000)
ok("DownloadBSSFw", ar1.DownloadBSSFw(FW_PATH .. "\\radarss\\xwr22xx_radarss.bin"))
RSTD.Sleep(2000)
ok("DownloadMSSFw", ar1.DownloadMSSFw(FW_PATH .. "\\masterss\\xwr22xx_masterss.bin"))
RSTD.Sleep(2000)
ok("PowerOn", ar1.PowerOn(1, 1000, 0, 0))
RSTD.Sleep(1000)
ok("RfEnable", ar1.RfEnable())
RSTD.Sleep(1000)

-- 3 TX and 4 RX on, 16-bit, complex 1x, I first
ok("ChanNAdcConfig", ar1.ChanNAdcConfig(1, 1, 1, 1, 1, 1, 1, 2, 1, 0))
-- Required by TI's board guide (SPRUIT8D, 3.1) to prevent damage to the chip
ok("RfLdoBypassConfig", ar1.RfLdoBypassConfig(0x3))
ok("LPModConfig", ar1.LPModConfig(0, 0))
RSTD.Sleep(1000)
ok("RfInit", ar1.RfInit())
RSTD.Sleep(1000)

-- Four-lane LVDS, as this chip uses
ok("DataPathConfig", ar1.DataPathConfig(1, 1, 0))
ok("LvdsClkConfig", ar1.LvdsClkConfig(1, 1))
ok("LVDSLaneConfig", ar1.LVDSLaneConfig(0, 1, 1, 1, 1, 1, 0, 0))

-- profile, start, idle, ADC start, ramp end, 3 TX power backoffs, 3 TX phases,
-- slope, TX start, samples, sample rate, HPF1 175 kHz, HPF2 350 kHz, RX gain
ok("ProfileConfig", ar1.ProfileConfig(0, START_GHZ, IDLE_US, ADC_START_US, RAMP_END_US,
  0, 0, 0, 0, 0, 0, SLOPE_MHZ_US, 0, ADC_SAMPLES, SAMPLE_KSPS, 0, 0, RX_GAIN_DB))
local function tx(n) if USE_TX == n then return 1 end return 0 end
ok("ChirpConfig", ar1.ChirpConfig(0, 0, 0, 0, 0, 0, 0, tx(0), tx(1), tx(2)))
-- first chirp, last chirp, frames, loops, period, trigger delay, dummy chirps, 1 = software trigger
ok("FrameConfig", ar1.FrameConfig(0, 0, FRAMES, CHIRPS, FRAME_MS, 0, 0, 1))

ok("SelectCaptureDevice", ar1.SelectCaptureDevice("DCA1000"))
ok("EthInit", ar1.CaptureCardConfig_EthInit("192.168.33.30", "192.168.33.180", "12:34:56:78:90:12", 4096, 4098))
ok("CaptureMode", ar1.CaptureCardConfig_Mode(1, 1, 1, 2, 3, 30))   -- second value: 1 = four lanes
ok("PacketDelay", ar1.CaptureCardConfig_PacketDelay(25))

ok("StartRecord", ar1.CaptureCardConfig_StartRecord(SAVE_PATH, 1))
RSTD.Sleep(1000)
ok("StartFrame", ar1.StartFrame())
RSTD.Sleep(FRAMES * FRAME_MS + 3000)

-- Puts network packets in order, fills lost ones with zeros and opens TI's plot
ar1.StartMatlabPostProc(SAVE_PATH)
print("Finished. Now read " .. SAVE_PATH .. " with radar_range.py")
