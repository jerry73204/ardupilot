// Winbond W25N01GV 1 Gbit SPI NAND for ArduPilot's littlefs w25nxx backend
// (libraries/AP_Filesystem/AP_Filesystem_FlashMemory_LittleFS.cpp) and the
// AP_Logger_W25NXX block logger. 1024 blocks x 64 pages x (2048 + 64) bytes.
//
// The backing file holds every page, spare area included, in page order and
// must be exactly 138412032 bytes; a missing file is created erased (0xFF).
// Program and erase write through to the file, so logs survive restarts.
//
// Simplifications: operations finish at once (BUSY never set), ECC status is
// always clean, the block protection register is stored but not enforced,
// and reads always use buffer mode (the drivers set BUF=1).
//
using System;
using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Storage
{
    public class AP_W25NFlash : ISPIPeripheral, IGPIOReceiver, IDisposable
    {
        public AP_W25NFlash(string backingFile)
        {
            this.backingFile = backingFile;
            if(File.Exists(backingFile))
            {
                var length = new FileInfo(backingFile).Length;
                if(length != Size)
                {
                    throw new ConstructionException(string.Format(
                        "W25N01GV backing file {0} is {1} bytes; it must be exactly {2} bytes",
                        backingFile, length, Size));
                }
            }
            else
            {
                CreateErased(backingFile);
            }
            image = new FileStream(backingFile, FileMode.Open, FileAccess.ReadWrite, FileShare.Read);
            Reset();
        }

        public void Reset()
        {
            EndTransaction();
            writeEnabled = false;
            protection = ProtectionDefault;
            configuration = ConfigurationDefault;
            for(var i = 0; i < buffer.Length; i++)
            {
                buffer[i] = 0xFF;
            }
        }

        public void Dispose()
        {
            image.Dispose();
        }

        public byte Transmit(byte value)
        {
            var index = transferByte++;
            if(index == 0)
            {
                StartCommand((Command)value);
                return 0;
            }

            switch(command)
            {
            case Command.ReadId:
                // one dummy byte, then manufacturer and device ID
                return index >= 2 && index - 2 < DeviceId.Length ? DeviceId[index - 2] : (byte)0;
            case Command.GetFeature:
            case Command.GetFeatureAlt:
                if(index == 1)
                {
                    register = value;
                    return 0;
                }
                return ReadRegister(register);
            case Command.SetFeature:
            case Command.SetFeatureAlt:
                if(index == 1)
                {
                    register = value;
                }
                else if(index == 2)
                {
                    WriteRegister(register, value);
                }
                return 0;
            case Command.PageDataRead:
            case Command.ProgramExecute:
            case Command.BlockErase:
                // 8 dummy clocks, then a 16-bit page address
                if(index == 2 || index == 3)
                {
                    address = (address << 8) | value;
                }
                if(index == 3)
                {
                    ExecutePageCommand(address);
                }
                return 0;
            case Command.Read:
            case Command.FastRead:
                // 16-bit column address, 8 dummy clocks, then data
                if(index <= 2)
                {
                    column = (column << 8) | value;
                    return 0;
                }
                if(index == 3)
                {
                    return 0;
                }
                return column < PageSize ? buffer[column++] : (byte)0xFF;
            case Command.ProgramLoad:
            case Command.RandomProgramLoad:
                if(index <= 2)
                {
                    column = (column << 8) | value;
                    return 0;
                }
                if(column < PageSize)
                {
                    buffer[column++] = value;
                }
                return 0;
            default:
                return 0;
            }
        }

        public void FinishTransmission()
        {
            // AP_SPIMultiplexer suppresses the STM32 model's TSIZE-boundary
            // callbacks and forwards only the real GPIO CS-deassert edge.
            EndTransaction();
        }

        public void OnGPIO(int number, bool value)
        {
            if(value)
            {
                EndTransaction();
            }
        }

        private void StartCommand(Command opcode)
        {
            command = opcode;
            switch(opcode)
            {
            case Command.WriteEnable:
                writeEnabled = true;
                break;
            case Command.WriteDisable:
                writeEnabled = false;
                break;
            case Command.DeviceReset:
                writeEnabled = false;
                protection = ProtectionDefault;
                configuration = ConfigurationDefault;
                break;
            case Command.ProgramLoad:
                // Load Program Data clears the rest of the buffer;
                // Random Load Program Data keeps it
                for(var i = 0; i < buffer.Length; i++)
                {
                    buffer[i] = 0xFF;
                }
                break;
            }
        }

        private void ExecutePageCommand(int page)
        {
            switch(command)
            {
            case Command.PageDataRead:
                image.Seek((long)page * PageSize, SeekOrigin.Begin);
                ReadFully(buffer);
                break;
            case Command.ProgramExecute:
                if(!writeEnabled)
                {
                    this.Log(LogLevel.Warning, "Program execute of page {0} without write enable ignored", page);
                    break;
                }
                // NAND programming can only clear bits
                var current = new byte[PageSize];
                image.Seek((long)page * PageSize, SeekOrigin.Begin);
                ReadFully(current);
                for(var i = 0; i < PageSize; i++)
                {
                    current[i] &= buffer[i];
                }
                Persist((long)page * PageSize, current);
                writeEnabled = false;
                break;
            case Command.BlockErase:
                if(!writeEnabled)
                {
                    this.Log(LogLevel.Warning, "Block erase at page {0} without write enable ignored", page);
                    break;
                }
                var block = page / PagesPerBlock;
                Persist((long)block * BlockSize, Erased(BlockSize));
                writeEnabled = false;
                break;
            }
        }

        private byte ReadRegister(byte address)
        {
            switch(address)
            {
            case ProtectionRegister:
                return protection;
            case ConfigurationRegister:
                return configuration;
            case StatusRegister:
                // BUSY, E-FAIL, P-FAIL and ECC bits stay clear
                return writeEnabled ? StatusWriteEnableLatch : (byte)0;
            default:
                return 0;
            }
        }

        private void WriteRegister(byte address, byte value)
        {
            switch(address)
            {
            case ProtectionRegister:
                protection = value;
                break;
            case ConfigurationRegister:
                configuration = value;
                if((value & ConfigurationBufferMode) == 0)
                {
                    this.Log(LogLevel.Warning, "Continuous read mode (BUF=0) is not modelled; reads stay in buffer mode");
                }
                break;
            }
        }

        private void EndTransaction()
        {
            command = Command.None;
            transferByte = 0;
            address = 0;
            column = 0;
            register = 0;
        }

        private void ReadFully(byte[] destination)
        {
            var offset = 0;
            while(offset < destination.Length)
            {
                var count = image.Read(destination, offset, destination.Length - offset);
                if(count <= 0)
                {
                    throw new IOException("short read from " + backingFile);
                }
                offset += count;
            }
        }

        private void Persist(long offset, byte[] data)
        {
            try
            {
                image.Seek(offset, SeekOrigin.Begin);
                image.Write(data, 0, data.Length);
                image.Flush();
            }
            catch(Exception error)
            {
                this.Log(LogLevel.Error, "Failed to persist NAND to {0}: {1}", backingFile, error.Message);
            }
        }

        private static byte[] Erased(int length)
        {
            var data = new byte[length];
            for(var i = 0; i < data.Length; i++)
            {
                data[i] = 0xFF;
            }
            return data;
        }

        private static void CreateErased(string fileName)
        {
            var directory = Path.GetDirectoryName(fileName);
            if(!string.IsNullOrEmpty(directory))
            {
                Directory.CreateDirectory(directory);
            }
            var temporary = fileName + ".tmp";
            var erased = Erased(BlockSize);
            using(var stream = new FileStream(temporary, FileMode.Create, FileAccess.Write))
            {
                for(var block = 0; block < Blocks; block++)
                {
                    stream.Write(erased, 0, erased.Length);
                }
            }
            File.Move(temporary, fileName);
        }

        private readonly string backingFile;
        private readonly FileStream image;
        private readonly byte[] buffer = new byte[PageSize];
        private Command command;
        private int transferByte;
        private int address;
        private int column;
        private byte register;
        private bool writeEnabled;
        private byte protection;
        private byte configuration;

        private static readonly byte[] DeviceId = {0xEF, 0xAA, 0x21};

        private const int Blocks = 1024;
        private const int PagesPerBlock = 64;
        private const int PageSize = 2048 + 64;
        private const int BlockSize = PagesPerBlock * PageSize;
        private const long Size = (long)Blocks * BlockSize;

        private const byte ProtectionRegister = 0xA0;
        private const byte ConfigurationRegister = 0xB0;
        private const byte StatusRegister = 0xC0;
        private const byte StatusWriteEnableLatch = 1 << 1;
        private const byte ConfigurationBufferMode = 1 << 3;
        // power-up defaults: all blocks locked; ECC on, buffer read mode
        private const byte ProtectionDefault = 0x7C;
        private const byte ConfigurationDefault = 0x18;

        private enum Command : byte
        {
            None = 0x00,
            SetFeatureAlt = 0x01,
            ProgramLoad = 0x02,
            Read = 0x03,
            WriteDisable = 0x04,
            GetFeatureAlt = 0x05,
            WriteEnable = 0x06,
            FastRead = 0x0B,
            GetFeature = 0x0F,
            ProgramExecute = 0x10,
            PageDataRead = 0x13,
            SetFeature = 0x1F,
            RandomProgramLoad = 0x84,
            ReadId = 0x9F,
            BlockErase = 0xD8,
            DeviceReset = 0xFF,
        }
    }
}
