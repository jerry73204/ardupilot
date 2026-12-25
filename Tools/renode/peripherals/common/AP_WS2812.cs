//
// WS2812 (NeoPixel) string on one STM32 timer channel, as ArduPilot's
// RCOutput drives it for SERVOn_FUNCTION 120..123.
//
// RCOutput sets the timer group to an 800 kHz bit clock, fills an
// interleaved duty-cycle buffer (4 channels, one pad bit, 24 GRB bits per
// LED most significant first, 8 pad bits) and sends it with one TIMx_UP
// DMA burst into TIMx_DMAR. On hardware each timer update moves one group
// of four words into CCR1..4.
//
// Renode's STM32DMA moves a memory-to-peripheral transfer whole when the
// stream is enabled, and sets TCIF and raises the stream interrupt then
// (AP_STM32DMA_Fixup clears EN as hardware does at the end). The timer,
// however, keeps overflowing at the bit rate for as long as the output is
// in LED mode, between frames too, and Renode then stops the CPU about
// 1.6 million times per emulated second (update plus CC1 events). That
// made a board with a LED string ~20x slower than real time.
//
// This model therefore:
//  * decodes each burst when the firmware enables the stream with PAR at
//    this timer's DMAR, so tests and the monitor can read the colours;
//  * holds the timer's counter (the base LimitTimer and the capture/compare
//    channel timers) while the firmware has it running with a bit period
//    in the WS2812 range. Nothing observes the bit timing; the DMA burst
//    does not depend on it. Any other timer setup on the same output
//    (servo PWM, DShot, ProfiLED) runs unchanged.
//
// Renode's STM32_Timer does not implement DCR or DMAR, so the burst
// length is ArduPilot's fixed DBL(3), i.e. four channels per update.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.DMA;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public sealed class AP_WS2812 : IDoubleWordPeripheral, IKnownSize
    {
        // channel is the timer channel (1-4) of the LED output, output the
        // servo output number (from 1), for the monitor only
        public AP_WS2812(IMachine machine, STM32_Timer timer, uint timerAddress,
            STM32DMA dma, int stream, int channel, int output = 0)
        {
            if(channel < 1 || channel > Channels)
            {
                throw new ConstructionException("channel must be 1..4");
            }
            if(stream < 0 || stream >= StreamsPerController)
            {
                throw new ConstructionException("stream must be 0..7");
            }
            this.machine = machine;
            this.timer = timer;
            this.dma = dma;
            this.stream = stream;
            this.channel = channel - 1;
            Output = output;
            dmarAddress = timerAddress + DmaAddressForFullTransfer;

            var registersField = typeof(STM32_Timer).GetField("registers", BindingFlags.NonPublic | BindingFlags.Instance);
            var channelsField = typeof(STM32_Timer).GetField("channels", BindingFlags.NonPublic | BindingFlags.Instance);
            if(registersField == null || channelsField == null)
            {
                throw new ConstructionException("STM32_Timer internals changed - revisit AP_WS2812");
            }
            var registers = (DoubleWordRegisterCollection)registersField.GetValue(timer);
            channelTimers = new List<LimitTimer>();
            foreach(var ccChannel in (Array)channelsField.GetValue(timer))
            {
                var timerField = ccChannel.GetType().GetField("Timer", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance);
                if(timerField == null)
                {
                    throw new ConstructionException("STM32_Timer channel internals changed - revisit AP_WS2812");
                }
                channelTimers.Add((LimitTimer)timerField.GetValue(ccChannel));
            }

            // CEN as the firmware wrote it: the stock model reports a held
            // counter as disabled
            registers.AddBeforeWriteHook(Control1, (offset, value) =>
            {
                counterEnable = (value & CounterEnable) != 0;
                return null;
            });
            // any of these can restart the counter or a channel timer
            foreach(var offset in TimerOffsets)
            {
                registers.AddAfterWriteHook(offset, (_, __) => HoldBitClock());
            }
            dma.RegistersCollection.AddBeforeWriteHook(StreamConfiguration, (offset, value) =>
            {
                StreamWritten(value);
                return null;
            });
        }

        public void Reset()
        {
            counterEnable = false;
            frames = 0;
            colours = new (byte, byte, byte)[0];
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return (uint)frames;
            case 0x04: return (uint)colours.Length;
            default:
                var index = (offset - ColourBase) / 4;
                if(offset >= ColourBase && index < colours.Length)
                {
                    var (red, green, blue) = colours[index];
                    return (uint)(red << 16 | green << 8 | blue);
                }
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
        }

        public long Size => 0x100;

        public int Output { get; }

        // frames decoded since reset
        public int Frames => frames;

        // whether the timer counter is being held for LED output
        public bool BitClockHeld { get; private set; }

        // the last frame, first LED first, as RGB
        public string Colours =>
            "[" + string.Join(", ", colours.Select(c => string.Format("({0}, {1}, {2})", c.Item1, c.Item2, c.Item3))) + "]";

        private void HoldBitClock()
        {
            BitClockHeld = counterEnable && IsLedBitClock();
            if(!BitClockHeld)
            {
                return;
            }
            timer.Enabled = false;
            foreach(var channelTimer in channelTimers)
            {
                channelTimer.Enabled = false;
            }
        }

        private bool IsLedBitClock()
        {
            var clock = timer.Frequency;
            if(clock == 0)
            {
                return false;
            }
            var ticks = (timer.ReadDoubleWord(Prescaler) + 1UL) * (timer.ReadDoubleWord(AutoReload) + 1UL);
            var bitrate = clock / ticks;
            return bitrate >= MinimumBitrate && bitrate <= MaximumBitrate;
        }

        private void StreamWritten(uint configuration)
        {
            if((configuration & StreamEnable) == 0 ||
               (configuration & DirectionMask) != MemoryToPeripheral ||
               dma.ReadDoubleWord(StreamPeripheral) != dmarAddress)
            {
                return;
            }
            var count = dma.ReadDoubleWord(StreamCount);
            var memory = dma.ReadDoubleWord(StreamMemory);
            var size = 1u << (int)((configuration >> MemorySizeShift) & 3);
            var half = (timer.ReadDoubleWord(AutoReload) + 1) / 2;
            var bits = new List<bool>();
            for(var word = (uint)channel; word < count; word += Channels)
            {
                var address = memory + word * size;
                var duty = size == 4 ? machine.SystemBus.ReadDoubleWord(address) :
                    size == 2 ? machine.SystemBus.ReadWord(address) : machine.SystemBus.ReadByte(address);
                // 0 is the idle-low pad before and after the LED data
                if(duty != 0)
                {
                    bits.Add(duty > half);
                }
            }
            var decoded = new (byte, byte, byte)[bits.Count / BitsPerLed];
            for(var led = 0; led < decoded.Length; led++)
            {
                var green = Byte(bits, led * BitsPerLed);
                var red = Byte(bits, led * BitsPerLed + 8);
                var blue = Byte(bits, led * BitsPerLed + 16);
                decoded[led] = (red, green, blue);
            }
            colours = decoded;
            frames++;
        }

        private static byte Byte(List<bool> bits, int start)
        {
            var value = 0;
            for(var bit = 0; bit < 8; bit++)
            {
                value = (value << 1) | (bits[start + bit] ? 1 : 0);
            }
            return (byte)value;
        }

        private long StreamConfiguration => StreamBase + StreamStride * stream;
        private long StreamCount => StreamConfiguration + 0x04;
        private long StreamPeripheral => StreamConfiguration + 0x08;
        private long StreamMemory => StreamConfiguration + 0x0C;

        private readonly IMachine machine;
        private readonly STM32_Timer timer;
        private readonly STM32DMA dma;
        private readonly int stream;
        private readonly int channel;
        private readonly uint dmarAddress;
        private readonly List<LimitTimer> channelTimers;
        private bool counterEnable;
        private int frames;
        private (byte, byte, byte)[] colours = new (byte, byte, byte)[0];

        // WS2812 is 800 kHz; DShot600/1200 and ProfiLED (1.5 MHz) stay out
        private const ulong MinimumBitrate = 700000;
        private const ulong MaximumBitrate = 900000;
        private const int Channels = 4;
        private const int BitsPerLed = 24;
        private const int StreamsPerController = 8;
        private const long ColourBase = 0x10;

        private const long StreamBase = 0x10;
        private const long StreamStride = 0x18;
        private const uint StreamEnable = 1;
        private const uint DirectionMask = 3u << 6;
        private const uint MemoryToPeripheral = 1u << 6;
        private const int MemorySizeShift = 13;

        private const long Control1 = 0x00;
        private const uint CounterEnable = 1;
        private const long Prescaler = 0x28;
        private const long AutoReload = 0x2C;
        private const uint DmaAddressForFullTransfer = 0x4C;
        private static readonly long[] TimerOffsets = {
            0x00, 0x04, 0x08, 0x0C, 0x14, 0x18, 0x1C, 0x20, 0x24, 0x28, 0x2C,
            0x34, 0x38, 0x3C, 0x40,
        };
    }
}
