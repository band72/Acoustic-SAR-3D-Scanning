-- ============================================================================
-- TI mmWave Studio script: AWR2243BOOST + DCA1000EVM, path-tracking profile
-- Purpose: TX1 and TX3 in turn, 4 RX, 10 scans a second, each started by a pulse
--          from the timing board on SYNC_IN. Read by rig-sensors (rig_fusion/).
-- Status:  NOT YET RUN ON HARDWARE. The settings follow TI's documents and
--          examples; check every "ok" line in the output on the first run.
--
-- By calculation: 60 m range in 23 cm steps, speeds up to 12.1 m/s (43 km/h) in
--   0.19 m/s steps, about 84 Mbit/s. A faster car looks slower than it is.
--
-- Before running:
--   1. On the DCA1000EVM, set switch SW2.3 to 4-lane capture (1243_MODE).
--   2. Wire the timing board's radar output to SYNC_IN: J5 pin 9 in TI's board
--      guide (SPRUIT8D, Table 2-2). Check your board revision. Share a ground.
--      The pulse must be longer than 25 ns and shorter than 4 us (errata MSS#44A).
--   3. Give the computer that runs rig-sensors the address 192.168.33.30.
--      rig-sensors sets up the capture card itself; TI's command-line tool is not needed.
--   4. If you change a value below, change it in the [radar] table of the
--      rig-sensors settings too.
-- rig-sensors can start before or after this script. To stop: ar1.StopFrame()
-- ============================================================================

COM_PORT = 4                      -- XDS110 "Application/User UART" in Device Manager
FW_PATH = "C:\\ti\\mmwave_dfp_02_02_04_00\\rf_eval\\rf_eval_firmware"

-- Chirp profile
START_GHZ = 77.0
SLOPE_MHZ_US = 25.0               -- 518 steps of the chip's 48.28 kHz/us
IDLE_US = 7.0                     -- with RAMP_END_US: 40 us from chirp to chirp
ADC_START_US = 4.0
RAMP_END_US = 33.0                -- ends at 77.83 GHz
ADC_SAMPLES = 256                 -- 25.6 us sampled, 0.64 GHz, 23 cm steps
SAMPLE_KSPS = 10000               -- 60 m maximum range
RX_GAIN_DB = 36

-- 128 loops of 2 chirps take 10.2 ms. The chip needs the pulse period to be longer
-- than the frame period.
LOOPS = 128
FRAME_MS = 90.0
PULSE_MS = 100.0                  -- 10 Hz; must match RATE on the timing board

local function ok(name, code)
  if code ~= 0 then error(name .. " failed with code " .. tostring(code)) end
  print("ok  " .. name)
end

if PULSE_MS <= FRAME_MS then error("PULSE_MS must be longer than FRAME_MS") end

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
-- This board feeds the RF rails 1.0 V; TI's guide (SPRUIT8D, 3.1) requires this
-- setting to prevent damage to the chip and to support the third transmitter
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

-- TX1 and TX3 in turn: together with the 4 RX, a row of 8 receivers. (The chip
-- counts them as TX0 and TX2. TX2 on the board sits higher and is not used.)
ok("ChirpConfig TX1", ar1.ChirpConfig(0, 0, 0, 0, 0, 0, 0, 1, 0, 0))
ok("ChirpConfig TX3", ar1.ChirpConfig(1, 1, 0, 0, 0, 0, 0, 0, 0, 1))
-- first chirp, last chirp, frames (0 = until stopped), loops, period,
-- trigger delay, dummy chirps, 2 = hardware trigger on SYNC_IN
-- Older mmWave Studio versions have no dummy-chirp value (7 values, not 8). Type
-- "help ar1.FrameConfig" in the Lua shell to check yours before the first run.
ok("FrameConfig", ar1.FrameConfig(0, 1, 0, LOOPS, FRAME_MS, 0, 0, 2))

-- Arms the radar; each SYNC_IN pulse then starts one frame
ok("StartFrame", ar1.StartFrame())
print("Armed. Expecting a SYNC_IN pulse every " .. PULSE_MS .. " ms. Run ar1.StopFrame() to stop")
