using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// Erases the flash's pages. Writing goes straight to the memory, but only blank places are allowed.
    /// The real processor stands still meanwhile, so nothing may happen here while the motor runs.
    public class Flash : IDoubleWordPeripheral, IKnownSize
    {
        public Flash(IMachine machine, Card card)
        {
            this.machine = machine;
            this.card = card;
        }

        public long Size => 0x400;

        public void Reset()
        {
            keys = 0;
            control = Locked;
        }

        /// As in a new chip.
        public void EraseMemory()
        {
            for(var page = First; page < End; page += PageSize)
            {
                Erase(page);
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
                case 0x0C: return done ? 0x20u : 0;
                case 0x10: return control;
                default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
                case 0x04:
                    keys = keys == 0 && value == 0x45670123 ? 1 : keys == 1 && value == 0xCDEF89AB ? 2 : 0;
                    if(keys == 2)
                    {
                        control &= ~Locked;
                        keys = 0;
                    }
                    break;
                case 0x0C:
                    done = done && (value & 0x20) == 0;
                    break;
                case 0x10:
                    if((control & Locked) != 0)
                    {
                        card.Complain(value == control, "the flash is locked");
                        break;
                    }
                    card.Complain((value & 3) == 0 || !card.IsStepping, "the flash is changed while the motor runs");
                    control = value & ~Start;
                    if((value & Start) != 0)
                    {
                        card.Complain((value & 2) != 0 && page >= First && page < End, "the wrong page is erased");
                        Erase(page);
                        done = true;
                    }
                    break;
                case 0x14:
                    page = value;
                    break;
            }
        }

        private void Erase(uint from)
        {
            for(var i = 0u; i < PageSize; i += 4)
            {
                machine.SystemBus.WriteDoubleWord(from + i, 0xFFFFFFFF);
            }
        }

        private const uint First = 0x0801C000;
        private const uint End = 0x08020000;
        private const uint PageSize = 2048;
        private const uint Start = 0x40;
        private const uint Locked = 0x80;

        private readonly IMachine machine;
        private readonly Card card;
        private int keys;
        private uint control = Locked;
        private uint page;
        private bool done;
    }
}
