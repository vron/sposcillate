using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// The parts of TIM2 that `embassy_time` uses, counting at 1 MHz.
    /// Renode's own model never reports a compare value of 0, and the real
    /// chip does.
    public class ClockTimer : IDoubleWordPeripheral, IWordPeripheral, IKnownSize
    {
        public ClockTimer(IMachine machine)
        {
            this.machine = machine;
            counter = new LimitTimer(machine.ClockSource, TicksPerSecond, this, "counter", Period,
                Direction.Ascending, false, WorkMode.Periodic, true, true);
            counter.LimitReached += () => SetFlag(0);
            for(var i = 0; i < compare.Length; i++)
            {
                var channel = i;
                compare[i] = new LimitTimer(machine.ClockSource, TicksPerSecond, this, $"compare{i}", Period,
                    Direction.Ascending, false, WorkMode.OneShot, true, true);
                compare[i].LimitReached += () =>
                {
                    Arm(channel, Period);
                    SetFlag(channel + 1);
                };
            }
        }

        public void Reset()
        {
            flags = enabledInterrupts = 0;
            counter.Enabled = false;
            counter.Value = 0;
            for(var i = 0; i < compare.Length; i++)
            {
                compareValue[i] = 0;
                compare[i].Enabled = false;
            }
            UpdateInterrupt();
        }

        public uint ReadDoubleWord(long offset)
        {
            SyncTime();
            switch(offset)
            {
                case 0x00: return counter.Enabled ? 1u : 0;
                case 0x0C: return enabledInterrupts;
                case 0x10: return flags;
                case 0x24: return (uint)counter.Value;
                case 0x34: return compareValue[0];
                case 0x38: return compareValue[1];
                default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            SyncTime();
            switch(offset)
            {
                case 0x00:
                    counter.Enabled = (value & 1) != 0;
                    ArmAll();
                    break;
                case 0x0C:
                    enabledInterrupts = value;
                    break;
                case 0x10:
                    flags &= value;
                    break;
                case 0x24:
                    counter.Value = value % Period;
                    ArmAll();
                    break;
                case 0x28:
                    if(value != Prescaler)
                    {
                        this.Log(LogLevel.Error, "The clock does not run at 1 MHz");
                    }
                    break;
                case 0x34:
                case 0x38:
                    compareValue[(offset - 0x34) / 4] = value % Period;
                    ArmAll();
                    break;
            }
            UpdateInterrupt();
        }

        public ushort ReadWord(long offset) => (ushort)ReadDoubleWord(offset);

        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset, value);

        public GPIO IRQ { get; } = new GPIO();
        public long Size => 0x400;

        private void SyncTime()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var cpu))
            {
                cpu.SyncTime();
            }
        }

        private void ArmAll()
        {
            for(var i = 0; i < compare.Length; i++)
            {
                var ticks = (compareValue[i] + Period - (uint)counter.Value) % Period;
                Arm(i, ticks == 0 ? Period : ticks);
            }
        }

        private void Arm(int channel, uint ticks)
        {
            compare[channel].Enabled = false;
            compare[channel].Limit = ticks;
            compare[channel].Value = 0;
            compare[channel].Enabled = counter.Enabled;
        }

        private void SetFlag(int bit)
        {
            flags |= 1u << bit;
            UpdateInterrupt();
        }

        private void UpdateInterrupt() => IRQ.Set((flags & enabledInterrupts) != 0);

        private const uint Period = 0x10000;
        private const uint TicksPerSecond = 1000000;
        // The timer gets 48 MHz.
        private const uint Prescaler = 48 - 1;

        private uint flags;
        private uint enabledInterrupts;
        private readonly uint[] compareValue = new uint[2];
        private readonly LimitTimer counter;
        private readonly LimitTimer[] compare = new LimitTimer[2];
        private readonly IMachine machine;
    }
}
