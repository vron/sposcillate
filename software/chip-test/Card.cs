using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// What the processor is connected to: the motor driver on SPI, the motor, the height switches,
    /// the knob's button and the display. It is also timer 15, which makes the steps, because
    /// Renode's own timer has no pulses that begin late in the period.
    public class Card : ISPIPeripheral, IGPIOReceiver, IDoubleWordPeripheral, IWordPeripheral, IKnownSize
    {
        public Card(IMachine machine)
        {
            this.machine = machine;
            timer = new LimitTimer(machine.ClockSource, 6000000, this, "steps", 0x10000, Direction.Ascending,
                false, WorkMode.Periodic, true, true);
            timer.LimitReached += OnPeriodEnd;
        }

        /// Nothing pressed: the switches connect to 0 V.
        public void Prepare()
        {
            foreach(var low in new[] { SwitchLow, SwitchHigh, EmergencyLow, EmergencyHigh })
            {
                low.Set(true);
                low.Set(false);
            }
            foreach(var high in new[] { Button, DriverErrorLow })
            {
                high.Set(false);
                high.Set(true);
            }
        }

        /// Of the processor. That stops the timer; the motor stays where it is.
        public void Reset()
        {
            timer.Enabled = false;
            control = 0;
            flag = false;
            IRQ.Set(false);
        }

        public string Report(string label)
        {
            var report = FormattableString.Invariant(
                $"## {label}|{display}|{position}|{highest}|{lowest}|{shortestPeriod:F1}|{IsOn}|{string.Join("; ", problems)}");
            highest = lowest = position;
            shortestPeriod = 1e9;
            return report;
        }

        public string OldDriver() => $"## old driver off {pins[OldDriverOff]}";

        public string Setting(int address) => $"## setting {address:X2}|{settings[address]:X8}";

        public bool DriverIsSilent { get; set; }
        /// The motor hangs on the old driver instead.
        public bool HasOldDriver { get; set; }
        /// Written to DRV_STATUS, which the firmware reads.
        public uint DriverStatus { get; set; }
        /// GSTAT. Writing ones clears it, as in the driver.
        public uint DriverErrors { get; set; }
        public GPIO IRQ { get; } = new GPIO();
        public GPIO SwitchLow { get; } = new GPIO();
        public GPIO SwitchHigh { get; } = new GPIO();
        public GPIO EmergencyLow { get; } = new GPIO();
        public GPIO EmergencyHigh { get; } = new GPIO();
        public GPIO Button { get; } = new GPIO();
        public GPIO DriverErrorLow { get; } = new GPIO();
        public long Size => 0x400;

        // ---- The motor driver

        public byte Transmit(byte data)
        {
            if(pins[Select])
            {
                Check(false, "SPI without chip select");
                return 0;
            }
            var reply = index == 0 ? (byte)0 : index < 5 ? (byte)(answer >> 8 * (4 - index)) : (byte)0;
            if(index == 0)
            {
                address = data;
                value = 0;
            }
            else
            {
                value = value << 8 | data;
            }
            index++;
            return DriverIsSilent ? (byte)0 : reply;
        }

        public void FinishTransmission()
        {
        }

        private void OnSelect(bool isHigh)
        {
            if(isHigh && index > 0)
            {
                Check(index == 5, "SPI message of the wrong length");
                var register = address & 0x7F;
                if((address & 0x80) != 0)
                {
                    settings[register] = value;
                    DriverErrors &= register == 0x01 ? ~value : ~0u;
                }
                else
                {
                    // Sent with the next message.
                    answer = register == 0x04 ? 0x30000000 : register == 0x6F ? DriverStatus : register == 0x01 ? DriverErrors : 0;
                }
            }
            index = 0;
        }

        public bool IsStepping => timer.Enabled;

        public void Complain(bool isRight, string problem) => Check(isRight, problem);

        private bool IsOn => !pins[EnableLow];

        // ---- Timer 15

        public uint ReadDoubleWord(long offset)
        {
            SyncTime();
            switch(offset)
            {
                case 0x00: return control & ~1u | (timer.Enabled ? 1u : 0);
                case 0x10: return flag ? 1u : 0;
                case 0x24: return (uint)timer.Value;
                default: return registers.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint v)
        {
            SyncTime();
            registers[offset] = v;
            switch(offset)
            {
                case 0x00:
                    control = v;
                    if((v & 1) != 0 && !timer.Enabled)
                    {
                        startedAt = Now();
                    }
                    timer.Enabled = (v & 1) != 0;
                    break;
                case 0x10:
                    flag = flag && (v & 1) != 0;
                    IRQ.Set(flag);
                    break;
                case 0x14:
                    // Starts over with the new period; no interrupt, as URS is set.
                    Check((control & 4) != 0, "the timer reports a step that was not sent");
                    timer.Value = 0;
                    timer.Limit = registers[0x2C] + 1;
                    break;
                case 0x24:
                    timer.Value = v;
                    break;
                case 0x28:
                    Check(v == 7, "the step timer does not run at 6 MHz");
                    break;
            }
        }

        public ushort ReadWord(long offset) => (ushort)ReadDoubleWord(offset);

        public void WriteWord(long offset, ushort v) => WriteDoubleWord(offset, v);

        private void OnPeriodEnd()
        {
            // The pulse is the last part of the period.
            Check((registers[0x18] & 0x70) == 0x70 && (registers[0x20] & 1) == 1 && (registers[0x44] & 0x8000) != 0,
                "the step pin is not set up");
            var now = Now();
            if(now - lastStep < 0.1)
            {
                // Renode sometimes calls twice at the same moment when the period changes.
                return;
            }
            Check((registers[0x2C] + 1 - registers[0x34]) / 6.0 >= 2.5, "pulse too short for the old driver");
            Check(startedAt - lastDirection >= 5 || lastDirection < startedAt - 5, "direction changed too late");
            shortestPeriod = Math.Min(shortestPeriod, now - lastStep);
            lastStep = now;
            Check(!flag, "a step was not counted in time");
            if(IsOn || HasOldDriver && !pins[OldDriverOff])
            {
                position += pins[DirectionPin] ? 1 : -1;
            }
            highest = Math.Max(highest, position);
            lowest = Math.Min(lowest, position);
            if((control & 2) != 0)
            {
                // UDIS: no update, so no new period and no interrupt.
                return;
            }
            timer.Limit = registers[0x2C] + 1;
            flag = true;
            IRQ.Set(true);
        }

        // ---- The pins

        public void OnGPIO(int number, bool level)
        {
            if(pins[number] == level)
            {
                return;
            }
            pins[number] = level;
            var now = Now();
            switch(number)
            {
                case Select:
                    OnSelect(level);
                    break;
                case DirectionPin:
                    Check(!timer.Enabled, "direction changed while stepping");
                    lastDirection = now;
                    break;
                case Clock:
                    Check(now - lastEdge >= 1, "display signals too fast");
                    lastEdge = now;
                    if(level)
                    {
                        OnDisplayBit();
                    }
                    break;
                case Data:
                    lastEdge = now;
                    if(pins[Clock])
                    {
                        OnDisplayStartOrStop(level);
                    }
                    break;
            }
        }

        // ---- The display

        private void OnDisplayStartOrStop(bool isStop)
        {
            if(isStop && bytes.Count == 7 && bytes[0] == 0xC0)
            {
                display = "";
                foreach(var register in new[] { 2, 1, 0, 5, 4, 3 })
                {
                    var digit = bytes[1 + register];
                    var at = Array.IndexOf(Segments, digit & 0x7F);
                    display += at < 0 ? '?' : Letters[at];
                    display += (digit & 0x80) != 0 ? "." : "";
                }
            }
            bytes.Clear();
            bits = 0;
            current = 0;
        }

        private void OnDisplayBit()
        {
            if(bits++ == 8)
            {
                bytes.Add(current);
                bits = 0;
                current = 0;
                return;
            }
            current |= (byte)(pins[Data] ? 1 << bits - 1 : 0);
        }

        private void Check(bool isRight, string problem)
        {
            // The pins change in any order while the chip starts.
            if(!isRight && Now() > 1000 && !problems.Contains(problem))
            {
                problems.Add(problem);
            }
        }

        private void SyncTime()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var cpu))
            {
                cpu.SyncTime();
            }
        }

        /// In microseconds.
        private double Now()
        {
            SyncTime();
            return machine.ElapsedVirtualTime.TimeElapsed.TotalMicroseconds;
        }

        private const int DirectionPin = 0;
        private const int Select = 1;
        private const int EnableLow = 2;
        private const int Clock = 3;
        private const int Data = 4;
        private const int OldDriverOff = 5;

        private const string Letters = "0123456789 -LUCErtoHAd?";
        private static readonly int[] Segments =
        {
            0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x00, 0x40, 0x38, 0x3E, 0x39, 0x79, 0x50, 0x78, 0x5C, 0x76, 0x77, 0x5E, 0x53,
        };

        private readonly IMachine machine;
        private readonly LimitTimer timer;
        private readonly Dictionary<long, uint> registers = new Dictionary<long, uint>
        {
            { 0x18, 0 }, { 0x20, 0 }, { 0x2C, 0xFFFF }, { 0x34, 0 }, { 0x44, 0 },
        };
        private readonly uint[] settings = new uint[128];
        private readonly bool[] pins = new bool[6];
        private readonly List<string> problems = new List<string>();
        private readonly List<byte> bytes = new List<byte>();
        private uint control;
        private bool flag;
        private int index;
        private byte address;
        private uint value;
        private uint answer;
        private int position;
        private int highest;
        private int lowest;
        private int bits;
        private byte current;
        private string display;
        private double startedAt;
        private double lastStep = -1e9;
        private double lastDirection = -1e9;
        private double lastEdge = -1e9;
        private double shortestPeriod = 1e9;
    }
}
