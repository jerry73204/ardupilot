# AP_FLAKE8_CLEAN

"""Exercise reset and flash behavior in Renode without vehicle firmware."""

import os
import re
import subprocess
import sys

from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import gen_board  # noqa: E402

from launch import clean_monitor_text  # noqa: E402
from process_utils import terminate_process_group  # noqa: E402


@pytest.fixture
def renode(tmp_path):
    executable = Path(os.environ.get('RENODE', ROOT / 'build/renode/renode'))
    if not executable.is_file():
        pytest.skip('build Renode or set RENODE')

    def run(script, check=True):
        path = tmp_path / 'test.resc'
        path.write_text(script)
        process = subprocess.Popen(
            [str(executable.resolve()), '--disable-xwt', '--console',
             '-e', 'include @%s' % path, '-e', 'quit'],
            cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            env=dict(os.environ, TMPDIR=str(tmp_path),
                     XDG_CONFIG_HOME=str(tmp_path / 'xdg')),
            start_new_session=True)
        try:
            stdout, _ = process.communicate(timeout=60)
        except subprocess.TimeoutExpired:
            terminate_process_group(process, graceful_timeout=0.2)
            stdout, _ = process.communicate()
            pytest.fail(clean_monitor_text(stdout))
        output = clean_monitor_text(stdout)
        if check:
            assert process.returncode == 0, output
            assert 'There was an error' not in output, output
        return output

    return run


def test_generated_gpio_defaults_survive_reset(tmp_path, renode):
    generated = gen_board.generate(ROOT, 'CubeOrangePlus', tmp_path / 'generated')
    script = generated['resc'].read_text()
    reset = re.search(r'macro reset\n""".*?"""\nrunMacro \$reset', script, re.S)
    assert reset is not None
    platform = tmp_path / 'gpio.repl'
    platform.write_text('''
flash: Memory.MappedMemory @ sysbus 0x08000000
    size: 0x200000
nvic: IRQControllers.NVIC @ sysbus 0xE000E000
    IRQ -> cpu@0
cpu: CPU.CortexM @ sysbus
    cpuType: "cortex-m7"
    nvic: nvic
gpioPortA: GPIOPort.STM32_GPIOPort @ sysbus <0x58020000, +0x400>
gpioPortB: GPIOPort.STM32_GPIOPort @ sysbus <0x58020400, +0x400>
gpioPortC: GPIOPort.STM32_GPIOPort @ sysbus <0x58020800, +0x400>
gpioPortE: GPIOPort.STM32_GPIOPort @ sysbus <0x58021000, +0x400>
''')
    output = renode('''
mach create
machine LoadPlatformDescription @%s
$vector_base=0x08020000
%s
sysbus ReadDoubleWord 0x58020410
machine Reset
sysbus ReadDoubleWord 0x58020410
cpu VectorTableOffset
''' % (platform, reset.group()))
    assert output.count('0x000000A0') == 2, output
    assert '0x08020000' in output, output


@pytest.mark.parametrize(('platform_name', 'address', 'page_size'), [
    ('stm32f103_base.repl', 0x08000800, 1024),
    ('stm32f105_base.repl', 0x08020800, 2048),
])
def test_f1_flash_page_geometry(renode, platform_name, address, page_size):
    includes = (HERE / 'scripts/ardupilot_f103.resc').read_text().split('mach create')[0]
    output = renode('''
$repo=@%s
include $repo/Tools/renode/peripherals/common/AP_SigrokInterface.cs
%s
mach create
machine LoadPlatformDescription @%s
sysbus WriteDoubleWord 0x%X 0x12345678
sysbus WriteDoubleWord 0x%X 0x12345678
sysbus WriteDoubleWord 0x%X 0x12345678
sysbus WriteDoubleWord 0x40022004 0x45670123
sysbus WriteDoubleWord 0x40022004 0xCDEF89AB
sysbus WriteDoubleWord 0x40022014 0x%X
sysbus WriteDoubleWord 0x40022010 0x42
sysbus ReadDoubleWord 0x%X
sysbus ReadDoubleWord 0x%X
sysbus ReadDoubleWord 0x%X
''' % (ROOT, includes, HERE / 'platforms' / platform_name,
       address, address + page_size - 4, address + page_size,
       address, address, address + page_size - 4, address + page_size))
    assert output.count('0xFFFFFFFF') == 2, output
    assert '0x12345678' in output, output


@pytest.mark.parametrize('blocked_write', [False, True])
def test_persistent_flash_replaces_existing_image(tmp_path, renode, blocked_write):
    image = tmp_path / 'flash.img'
    image.write_bytes(b'old image')
    temporary = image.with_name(image.name + '.tmp')
    if blocked_write:
        temporary.mkdir()
    platform = tmp_path / 'flash.repl'
    platform.write_text('''
flash: Memory.MappedMemory @ sysbus 0x08000000
    size: 0x1000
persistence: Miscellaneous.AP_PersistentMemory @ none
    fileName: "%s"
    address: 0x08000000
    size: 0x1000
''' % image)
    output = renode('''
include @%s
mach create
machine LoadPlatformDescription @%s
sysbus WriteDoubleWord 0x08000000 0x12345678
start
pause
''' % (HERE / 'peripherals/common/AP_PersistentMemory.cs', platform))
    if blocked_write:
        assert 'Failed to persist' in output
        assert image.read_bytes() == b'old image'
    else:
        assert image.read_bytes() == b'\x78\x56\x34\x12' + bytes(4092)
        assert not temporary.exists()


W25N_PAGE = 2048 + 64
W25N_PAGES_PER_BLOCK = 64
W25N_SIZE = 1024 * W25N_PAGES_PER_BLOCK * W25N_PAGE
W25N_MODEL = HERE / 'peripherals/storage/AP_W25NFlash.cs'


def _w25n_script(backing, frames):
    """Drive the chip with CS-framed byte lists and print every MISO byte.

    Each frame ends with a chip-select release (FinishTransmission). The
    MISO bytes of frame N are printed between W25N-BEGIN-N and W25N-END-N.
    """
    platform = backing.with_suffix('.repl')
    platform.write_text('spi1: SPI.STM32SPI @ sysbus 0x40013000\n'
                        '    series: STM32Series.F4\n'
                        'flash: Storage.AP_W25NFlash @ spi1\n'
                        '    backingFile: "%s"\n' % backing)
    lines = ['include @%s' % W25N_MODEL, 'mach create',
             'machine LoadPlatformDescription @%s' % platform]
    for index, frame in enumerate(frames):
        lines.append('echo "W25N-BEGIN-%d"' % index)
        lines += ['spi1.flash Transmit 0x%02X' % value for value in frame]
        lines += ['spi1.flash FinishTransmission', 'echo "W25N-END-%d"' % index]
    return '\n'.join(lines) + '\n'


def _w25n_run(renode, backing, frames):
    output = renode(_w25n_script(backing, frames))
    responses = []
    for index in range(len(frames)):
        body = output.split('W25N-BEGIN-%d' % index, 1)[1]
        body = body.split('W25N-END-%d' % index, 1)[0]
        responses.append(bytes(
            int(value, 16) for value in re.findall(r'^0x([0-9A-Fa-f]{2})\s*$', body, re.M)))
    return responses


def _w25n_page(block, page):
    return block * W25N_PAGES_PER_BLOCK + page


def _w25n_read(page, length=W25N_PAGE):
    # page data read into the buffer, then buffer read from column 0
    return [[0x13, 0x00, page >> 8, page & 0xFF],
            [0x03, 0x00, 0x00, 0x00] + [0x00] * length]


def _w25n_program(page, data, spare):
    return [[0x06],
            [0x02, 0x00, 0x00] + list(data),
            [0x84, 0x08, 0x00] + list(spare),
            [0x10, 0x00, page >> 8, page & 0xFF]]


def _w25n_erase(page):
    return [[0x06], [0xD8, 0x00, page >> 8, page & 0xFF]]


W25N_DATA = bytes((index * 7 + 3) & 0xFF for index in range(2048))
W25N_SPARE = bytes((0xA5 ^ index) for index in range(64))


def test_w25n_jedec_id(tmp_path, renode):
    backing = tmp_path / 'dataflash-w25n.bin'
    response, = _w25n_run(renode, backing, [[0x9F, 0, 0, 0, 0]])
    # one dummy byte follows the opcode, then the manufacturer/device ID
    assert response[2:5] == bytes([0xEF, 0xAA, 0x21]), response
    assert backing.stat().st_size == W25N_SIZE


def test_w25n_erase_reads_ff(tmp_path, renode):
    backing = tmp_path / 'dataflash-w25n.bin'
    page = _w25n_page(3, 5)
    image = bytearray(b'\xff' * W25N_SIZE)
    image[page * W25N_PAGE:(page + 1) * W25N_PAGE] = bytes(W25N_PAGE)
    backing.write_bytes(image)
    frames = _w25n_read(page) + _w25n_erase(_w25n_page(3, 0)) + _w25n_read(page)
    responses = _w25n_run(renode, backing, frames)
    assert responses[1][4:] == bytes(W25N_PAGE)
    assert responses[-1][4:] == b'\xff' * W25N_PAGE
    with backing.open('rb') as image_file:
        image_file.seek(_w25n_page(3, 0) * W25N_PAGE)
        assert image_file.read(W25N_PAGES_PER_BLOCK * W25N_PAGE) == (
            b'\xff' * W25N_PAGES_PER_BLOCK * W25N_PAGE)


def test_w25n_program_read_roundtrip(tmp_path, renode):
    backing = tmp_path / 'dataflash-w25n.bin'
    page = _w25n_page(3, 5)
    status = [0x05, 0xC0, 0x00]
    frames = (_w25n_program(page, W25N_DATA, W25N_SPARE) + [status] +
              _w25n_read(page) + _w25n_read(page + 1, 8))
    responses = _w25n_run(renode, backing, frames)
    # BUSY, WEL, E-FAIL and P-FAIL are all clear once the program completes
    assert responses[4][2] & 0x0F == 0
    assert responses[6][4:] == W25N_DATA + W25N_SPARE
    assert responses[8][4:] == b'\xff' * 8


def test_w25n_persists_across_reopen(tmp_path, renode):
    backing = tmp_path / 'dataflash-w25n.bin'
    page = _w25n_page(3, 5)
    _w25n_run(renode, backing, _w25n_program(page, W25N_DATA, W25N_SPARE))
    with backing.open('rb') as image_file:
        image_file.seek(page * W25N_PAGE)
        assert image_file.read(W25N_PAGE) == W25N_DATA + W25N_SPARE
    responses = _w25n_run(renode, backing, _w25n_read(page))
    assert responses[1][4:] == W25N_DATA + W25N_SPARE
    assert backing.stat().st_size == W25N_SIZE


def test_w25n_rejects_wrong_size_backing_file(tmp_path, renode):
    backing = tmp_path / 'dataflash-w25n.bin'
    backing.write_bytes(b'\xff' * 4096)
    output = renode(_w25n_script(backing, []), check=False)
    assert '138412032' in output, output
    assert backing.stat().st_size == 4096


@pytest.mark.parametrize('board', ['SDMODELH7V1', 'KakuteH7v2'])
def test_w25n_dataflash_wired_from_hwdef(tmp_path, board):
    # DATAFLASH littlefs:w25nxx on SPIDEV dataflash (SPI1, SDCARD_CS)
    generated = gen_board.generate(
        ROOT, board, tmp_path / 'generated', state_dir=tmp_path / 'state')
    repl = generated['repl'].read_text()
    assert re.search(r'^dataflash: Storage\.AP_W25NFlash @ spi1Mux \d+\n'
                     r'    backingFile: "%s"$' % re.escape(
                         str((tmp_path / 'state/dataflash-w25n.bin').resolve())),
                     repl, re.M), repl
    assert ('include $repo/Tools/renode/peripherals/storage/AP_W25NFlash.cs'
            in (HERE / 'scripts/ardupilot_h743.resc').read_text())


def test_w25n_dataflash_absent_without_hwdef_entry(tmp_path):
    generated = gen_board.generate(
        ROOT, 'MatekH743', tmp_path / 'generated', state_dir=tmp_path / 'state')
    assert 'AP_W25NFlash' not in generated['repl'].read_text()


# UART4 RX on SDMODELH7V1/KakuteH7v2 (the GPS port): hwdef gives
# STM32_UART_UART4_RX_DMA_STREAM = DMA2 stream 1 and the request is
# STM32_DMAMUX1_UART4_RX = 63, so DMAMUX1 channel 8 + 1 = 9 routes it.
UART4_RX_REQUEST = 63
DMA2_STREAM1 = 0x40020400 + 0x10 + 0x18 * 1
DMAMUX1_CHANNEL9 = 0x40020800 + 4 * 9
UART4 = 0x40004C00
# UARTDriver::dma_rx_enable: DMEIE | TEIE | TCIE | MINC | DIR_P2M (| EN)
RX_STREAM_MODE = (1 << 1) | (1 << 2) | (1 << 4) | (1 << 10)
# transfer complete, then an IDLE harvest part-way through a 64-byte
# bounce buffer, then the re-armed stream on the other buffer
UART4_RX_PHASES = (
    (0x38001000, 4, (0xB5, 0x62, 0x01, 0x07)),
    (0x38001100, 64, (0xB5, 0x62, 0x01)),
    (0x38001200, 64, (0xB5, 0x62, 0x0A, 0x04, 0x00)),
)


def _uart4_rx_dma_script(board_repl):
    includes = (HERE / 'scripts/ardupilot_h743.resc').read_text().split('mach create')[0]
    lines = [
        '$repo=@%s' % ROOT,
        'include $repo/Tools/renode/peripherals/common/AP_SigrokInterface.cs',
        'include $repo/Tools/renode/peripherals/common/AP_GPIOStimulus.cs',
        includes,
        'mach create',
        'machine LoadPlatformDescription @%s' % board_repl,
        # UARTDriver::begin: dmaSetRequestSource, PAR = &RDR
        'sysbus WriteDoubleWord 0x%08X %d' % (DMAMUX1_CHANNEL9, UART4_RX_REQUEST),
        'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM1 + 0x08, UART4 + 0x24),
        # BRR for 230400 baud at 100 MHz, CR3.DMAR, CR1 UE|RE|TE
        'sysbus WriteDoubleWord 0x%08X 434' % (UART4 + 0x0C),
        'sysbus WriteDoubleWord 0x%08X 0x40' % (UART4 + 0x08),
        'sysbus WriteDoubleWord 0x%08X 0x0D' % (UART4 + 0x00),
    ]
    for index, (buffer, count, data) in enumerate(UART4_RX_PHASES):
        lines += [
            # dmaStreamDisable, clear stream 1 flags (LIFCR), SetMemory0,
            # SetTransactionSize, SetMode, Enable
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM1, RX_STREAM_MODE),
            'sysbus WriteDoubleWord 0x40020408 0x%08X' % (0x3D << 6),
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM1 + 0x0C, buffer),
            'sysbus WriteDoubleWord 0x%08X %d' % (DMA2_STREAM1 + 0x04, count),
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM1, RX_STREAM_MODE | 1),
        ]
        lines += ['sysbus.uart4 WriteChar 0x%02X' % value for value in data]
        lines += ['echo "UART4-LISR%d"' % index, 'sysbus ReadDoubleWord 0x40020400',
                  'echo "UART4-NDTR%d"' % index,
                  'sysbus ReadDoubleWord 0x%08X' % (DMA2_STREAM1 + 0x04)]
    for index, (buffer, _, _) in enumerate(UART4_RX_PHASES):
        lines += ['echo "UART4-BUF%d"' % index, 'sysbus ReadBytes 0x%08X 8' % buffer]
    return '\n'.join(lines) + '\n'


def _monitor_value(output, marker):
    body = output.split(marker + '\n', 1)[1]
    return re.search(r'^\s*(0x[0-9A-Fa-f]+|\[[^\]]*\])\s*$', body, re.M).group(1)


def test_uart4_rx_dma_delivers_bytes(tmp_path, renode):
    """The generated SDMODELH7V1 platform moves UART4 RX bytes by DMA.

    Registers are programmed as UARTDriver::dma_rx_enable and the IDLE
    harvest do. The GPS on SERIAL4 depends on UART4 RX request 63 reaching
    DMA2 stream 1 through DMAMUX1, on transfer complete being raised, and
    on a stream re-armed after a partial harvest filling its new buffer
    from the start.
    """
    generated = gen_board.generate(
        ROOT, 'SDMODELH7V1', tmp_path / 'generated', state_dir=tmp_path / 'state')
    assert re.search(r'^uart4:\n    IRQ -> exti@30\n    ReceiveDmaRequest -> dmamux1@%d$'
                     % UART4_RX_REQUEST, generated['repl'].read_text(), re.M)
    output = renode(_uart4_rx_dma_script(generated['repl']))

    for index, (_, count, data) in enumerate(UART4_RX_PHASES):
        lisr = int(_monitor_value(output, 'UART4-LISR%d' % index), 16)
        # LISR bit 11: TCIF1, DMA2 stream 1 transfer complete
        assert bool(lisr & (1 << 11)) == (count == len(data)), output
        ndtr = int(_monitor_value(output, 'UART4-NDTR%d' % index), 16)
        assert ndtr == count - len(data), output
        values = _monitor_value(output, 'UART4-BUF%d' % index)
        got = [int(value, 16) for value in re.findall(r'0x[0-9A-Fa-f]+', values)]
        assert got[:len(data)] == list(data), output


# SDMODELH7V1/KakuteH7v2 default SERVO9_FUNCTION 120: a NeoPixel string on
# output 9 = PD12 TIM4_CH1. TIM4_UP is DMA2 stream 0 in the hwdef, request
# STM32_DMAMUX1_TIM4_UP = 32 through DMAMUX1 channel 8 + 0.
TIM4 = 0x40000800
TIM4_UP_REQUEST = 32
DMA2_STREAM0 = 0x40020400 + 0x10
DMAMUX1_CHANNEL8 = 0x40020800 + 4 * 8
WS2812_BUFFER = 0x38002000
# RCOutput::setup_group_DMA for 800 kHz on a 240 MHz timer clock:
# prescaler 37, NEOP_BIT_WIDTH_TICKS 8 so ARR 7, BIT_0 2 and BIT_1 6 ticks
WS2812_PSC = 37
WS2812_ARR = 7
WS2812_BIT0 = 2
WS2812_BIT1 = 6
# send_pulses_DMAR: DIR_M2P | MINC | PSIZE/MSIZE word | PL(3) | TEIE | TCIE
WS2812_STREAM_MODE = (1 << 6) | (1 << 10) | (2 << 11) | (2 << 13) | (3 << 16) | (1 << 2) | (1 << 4)
WS2812_COLOURS = ((0x11, 0x22, 0x33), (0xAA, 0xBB, 0xCC))


def _ws2812_buffer(colours, channel=0):
    '''RCOutput::fill_DMA_buffer_serial_led: 4 interleaved channels, one
    pad bit, 24 GRB bits per LED with the most significant first, 8 pad bits.'''
    bits = [None]
    for red, green, blue in colours:
        value = (green << 16) | (red << 8) | blue
        bits += [(value >> (23 - bit)) & 1 for bit in range(24)]
    bits += [None] * 8
    words = []
    for bit in bits:
        group = [0, 0, 0, 0]
        if bit is not None:
            group[channel] = WS2812_BIT1 if bit else WS2812_BIT0
        words += group
    return words


def _ws2812_script(board_repl, words, psc=WS2812_PSC, arr=WS2812_ARR):
    includes = (HERE / 'scripts/ardupilot_h743.resc').read_text().split('mach create')[0]
    lines = [
        '$repo=@%s' % ROOT,
        'include $repo/Tools/renode/peripherals/common/AP_SigrokInterface.cs',
        'include $repo/Tools/renode/peripherals/common/AP_GPIOStimulus.cs',
        includes,
        'mach create',
        'machine LoadPlatformDescription @%s' % board_repl,
        # the 240 MHz APB1 timer clock AP_STM32H7_RCC derives from the
        # firmware's PLL setup (64 MHz HSI out of reset)
        'sysbus.timer4 Frequency 240000000',
        # pwmStart: PSC, ARR, CH1 PWM mode 1 with preload, CC1E, DIER UDE,
        # CR1 ARPE | URS | CEN
        'sysbus WriteDoubleWord 0x%08X %d' % (TIM4 + 0x28, psc),
        'sysbus WriteDoubleWord 0x%08X %d' % (TIM4 + 0x2C, arr),
        'sysbus WriteDoubleWord 0x%08X 0x68' % (TIM4 + 0x18),
        'sysbus WriteDoubleWord 0x%08X 0x1' % (TIM4 + 0x20),
        'sysbus WriteDoubleWord 0x%08X 0x100' % (TIM4 + 0x0C),
        'sysbus WriteDoubleWord 0x%08X 0x85' % (TIM4 + 0x00),
        'echo "WS2812-TIMER"',
        'sysbus.timer4 Enabled',
    ]
    if words:
        lines += ['sysbus WriteDoubleWord 0x%08X %d' % (WS2812_BUFFER + 4 * index, word)
                  for index, word in enumerate(words)]
        lines += [
            # dmaSetRequestSource, PAR = &TIMx->DMAR, M0AR, NDTR, mode,
            # DCR = DBA(CCR1) | DBL(3), enable
            'sysbus WriteDoubleWord 0x%08X %d' % (DMAMUX1_CHANNEL8, TIM4_UP_REQUEST),
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM0 + 0x08, TIM4 + 0x4C),
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM0 + 0x0C, WS2812_BUFFER),
            'sysbus WriteDoubleWord 0x%08X %d' % (DMA2_STREAM0 + 0x04, len(words)),
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM0, WS2812_STREAM_MODE),
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (TIM4 + 0x48, 13 | (3 << 8)),
            'sysbus WriteDoubleWord 0x%08X 0x%08X' % (DMA2_STREAM0, WS2812_STREAM_MODE | 1),
            'echo "WS2812-LISR"', 'sysbus ReadDoubleWord 0x40020400',
            'echo "WS2812-NDTR"', 'sysbus ReadDoubleWord 0x%08X' % (DMA2_STREAM0 + 0x04),
            'echo "WS2812-CR"', 'sysbus ReadDoubleWord 0x%08X' % DMA2_STREAM0,
            'echo "WS2812-FRAMES"', 'sysbus.ws2812 Frames',
            'echo "WS2812-COLOURS"', 'sysbus.ws2812 Colours',
        ]
    return '\n'.join(lines) + '\n'


def _ws2812_platform(tmp_path):
    generated = gen_board.generate(
        ROOT, 'SDMODELH7V1', tmp_path / 'generated', state_dir=tmp_path / 'state')
    repl = generated['repl'].read_text()
    match = re.search(r'^ws2812: Miscellaneous\.AP_WS2812 @ sysbus 0x[0-9A-F]+\n'
                      r'((?:    .*\n)+)', repl, re.M)
    assert match is not None, repl
    assert match.group(1).splitlines() == [
        '    timer: timer4', '    timerAddress: 0x40000800',
        '    dma: dma2', '    stream: 0', '    channel: 1', '    output: 9'], repl
    return generated['repl']


def _monitor_line(output, marker):
    return output.split(marker + '\n', 1)[1].splitlines()[0].strip()


def test_ws2812_decodes_frame(tmp_path, renode):
    """A TIM4 DMAR burst for two LEDs decodes to their RGB colours.

    The buffer is laid out as RCOutput::fill_DMA_buffer_serial_led does,
    on the timer channel of servo output 9 with the other three channels
    of the group idle.
    """
    output = renode(_ws2812_script(_ws2812_platform(tmp_path),
                                   _ws2812_buffer(WS2812_COLOURS)))
    assert _monitor_line(output, 'WS2812-COLOURS') == \
        '[(17, 34, 51), (170, 187, 204)]', output


def test_ws2812_completes_dma(tmp_path, renode):
    """One burst leaves the stream as hardware does at the end of a send.

    TCIF0 is set (the TCIE interrupt that RCOutput::dma_up_irq_callback
    waits for), NDTR is 0, EN is clear, and the model saw one frame.
    """
    words = _ws2812_buffer(WS2812_COLOURS)
    output = renode(_ws2812_script(_ws2812_platform(tmp_path), words))
    lisr = int(_monitor_value(output, 'WS2812-LISR'), 16)
    # LISR bit 5: TCIF0, DMA2 stream 0 transfer complete
    assert lisr & (1 << 5), output
    assert int(_monitor_value(output, 'WS2812-NDTR'), 16) == 0, output
    assert int(_monitor_value(output, 'WS2812-CR'), 16) & 1 == 0, output
    assert int(_monitor_value(output, 'WS2812-FRAMES'), 16) == 1, output


@pytest.mark.parametrize(('psc', 'arr', 'stopped'), [
    # 800 kHz WS2812 bit clock: nothing observes the bit timing
    (WS2812_PSC, WS2812_ARR, True),
    # the same output back on 50 Hz servo PWM keeps a running timer
    (239, 19999, False),
])
def test_ws2812_stops_bit_clock(tmp_path, renode, psc, arr, stopped):
    """The 800 kHz LED bit clock is not emulated tick by tick.

    TIM4 overflowing at the WS2812 bit rate costs Renode ~13x of real
    time; the DMA burst is moved whole on enable, so the model holds the
    counter while the timer is set up for serial LED output.
    """
    output = renode(_ws2812_script(_ws2812_platform(tmp_path), None, psc, arr))
    assert _monitor_line(output, 'WS2812-TIMER') == str(not stopped), output
