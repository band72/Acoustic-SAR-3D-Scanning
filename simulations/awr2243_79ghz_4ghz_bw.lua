-- ============================================================================
-- TI mmWave Studio script: AWR2243BOOST + DCA1000EVM, moving SAR profile
-- Purpose: 3 TX x 4 RX TDM-MIMO frames, each started by a GNSS timepulse on
--          SYNC_IN, streamed over Ethernet to the Jetson at 192.168.33.30:4098.
-- Status:  NOT YET RUN ON HARDWARE. The settings follow TI's documents and
--          examples; check every "ok" line in the output on the first run.
--
-- Bandwidth: the file name says 4 GHz, but 4 GHz cannot be sampled here. The
--   ramp also covers the ADC start time and a short tail, and TI's errata
--   (SWRZ090C, ANA#53) says to stay below 80.5 GHz, not the 81 GHz in the
--   datasheet. This profile sweeps 3.49 GHz and samples 3.17 GHz of it.
-- Range: 24 m (79 ft) at most. For 100 ft use awr2243_100ft_bench.lua.
--
-- Before running:
--   1. On the DCA1000EVM, set switch SW2.3 to 4-lane capture (1243_MODE).
--   2. Wire the timepulse to SYNC_IN: J5 pin 9 in TI's board guide (SPRUIT8D,
--      Table 2-2). Check your board revision. Share a ground. Use 3.3 V, and
--      only drive the pin once the board is powered.
--   3. Set the GNSS receiver to one pulse every PULSE_MS. A plain 1PPS signal
--      also works, but gives only one frame per second.
--   4. Make each pulse longer than 25 ns and shorter than 4 us. Longer pulses
--      can cause a chip fault (errata MSS#44A); receiver defaults are often
--      much longer.
--   5. On the Jetson, set the address 192.168.33.30 and run TI's
--      DCA1000EVM_CLI_Control "fpga" and "record" commands with lvdsMode 1
--      (four lanes) and packetDelay_us 25.
--   6. Edit the settings below. Run "start_record" on the Jetson when this
--      script asks for it.
-- To stop, run ar1.StopFrame() here, then "stop_record" on the Jetson.
-- ============================================================================

COM_PORT = 4                      -- XDS110 "Application/User UART" in Device Manager
FW_PATH = "C:\\ti\\mmwave_dfp_02_02_04_00\\rf_eval\\rf_eval_firmware"

-- 0: the Jetson controls the DCA1000 and receives the data (normal use).
-- 1: bench check without the Jetson. This PC must then be 192.168.33.30, and
--    it saves the data to SAVE_PATH.
PC_RUNS_DCA1000 = 0
SAVE_PATH = "C:\\radar_data\\sar_check.bin"    -- the folder must exist
JETSON_WAIT_MS = 20000            -- time to run "start_record" before frames start

-- Chirp profile
START_GHZ = 77.0
SLOPE_MHZ_US = 63.488             -- 1315 steps of the chip's 48.28 kHz/us
IDLE_US = 7.0                     -- TI's typical ramp-down time above 3 GHz (SWRA553A)
ADC_START_US = 4.0
RAMP_END_US = 55.0                -- ends at 80.49 GHz, inside the 80.5 GHz limit
ADC_SAMPLES = 512                 -- 50 us sampled, 3.17 GHz, 4.7 cm resolution
SAMPLE_KSPS = 10240               -- 24.2 m (79 ft) maximum range
RX_GAIN_DB = 36

-- Frames: 32 loops of 3 chirps take 6 ms. The chip needs the pulse period to be
-- longer than the frame period, so 50 ms pulses go with a 45 ms frame period.
-- The pulses set the real rate: 20 frames/s, about 126 Mbps on average.
LOOPS = 32
FRAME_MS = 45.0
PULSE_MS = 50.0                   -- 20 Hz; must match the GNSS receiver setting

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

-- One transmitter per chirp, in turn, for 12 virtual receivers
ok("ChirpConfig TX0", ar1.ChirpConfig(0, 0, 0, 0, 0, 0, 0, 1, 0, 0))
ok("ChirpConfig TX1", ar1.ChirpConfig(1, 1, 0, 0, 0, 0, 0, 0, 1, 0))
ok("ChirpConfig TX2", ar1.ChirpConfig(2, 2, 0, 0, 0, 0, 0, 0, 0, 1))
-- first chirp, last chirp, frames (0 = until stopped), loops, period,
-- trigger delay, dummy chirps, 2 = hardware trigger on SYNC_IN
-- Older mmWave Studio versions have no dummy-chirp value (7 values, not 8). Type
-- "help ar1.FrameConfig" in the Lua shell to check yours before the first run.
ok("FrameConfig", ar1.FrameConfig(0, 2, 0, LOOPS, FRAME_MS, 0, 0, 2))

if PC_RUNS_DCA1000 == 1 then
  ok("SelectCaptureDevice", ar1.SelectCaptureDevice("DCA1000"))
  ok("EthInit", ar1.CaptureCardConfig_EthInit("192.168.33.30", "192.168.33.180", "12:34:56:78:90:12", 4096, 4098))
  ok("CaptureMode", ar1.CaptureCardConfig_Mode(1, 1, 1, 2, 3, 30))   -- second value: 1 = four lanes
  ok("PacketDelay", ar1.CaptureCardConfig_PacketDelay(25))
  ok("StartRecord", ar1.CaptureCardConfig_StartRecord(SAVE_PATH, 1))
  RSTD.Sleep(1000)
else
  print("Run start_record on the Jetson now. Frames are armed in " .. JETSON_WAIT_MS / 1000 .. " s")
  RSTD.Sleep(JETSON_WAIT_MS)
end

-- Arms the radar; each SYNC_IN pulse then starts one frame
ok("StartFrame", ar1.StartFrame())
print("Armed. Expecting a SYNC_IN pulse every " .. PULSE_MS .. " ms. Run ar1.StopFrame() to stop")
