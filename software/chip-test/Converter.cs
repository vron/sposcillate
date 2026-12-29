using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Analog
{
    /// The analog input that measures the 48 V. Renode's own never finishes a second measurement
    /// started by the program.
    public class Converter : IDoubleWordPeripheral, IKnownSize
    {
        /// In volts, on the card's 48 V plug. The card divides it by 100k over 4.7k.
        public decimal Supply { get; set; }
        public GPIO IRQ { get; } = new GPIO();
        public long Size => 0x400;

        public void Reset()
        {
            flags = enabled = control = 0;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
                case 0x00: return flags;
                case 0x04: return enabled;
                case 0x08: return control;
                case 0x28: return channels;
                case 0x40: return channels == 1 ? (uint)(Supply * 4.7m / 104.7m / 3.3m * 4095) : 0;
                default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
                case 0x00: flags &= ~value; break;
                case 0x04: enabled = value; break;
                case 0x08:
                    control = value & 1;
                    flags |= value & 1;             // ready
                    flags |= (value & 4) * 3;       // measured, all done
                    break;
                case 0x28: channels = value; break;
            }
            IRQ.Set((flags & enabled) != 0);
        }

        private uint flags;
        private uint enabled;
        private uint control;
        private uint channels;
    }
}
