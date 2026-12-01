import os
import sys

# toolchains options
ARCH        = 'risc-v'
CPU         = 'k3'      # libcpu/risc-v/spacemit/k3/
VENDOR      = 'spacemit'
CROSS_TOOL  = 'gcc'

RTT_ROOT = os.getenv('RTT_ROOT') or os.path.join(os.getcwd(), '..', '..')

if os.getenv('RTT_CC'):
    CROSS_TOOL = os.getenv('RTT_CC')

if CROSS_TOOL == 'gcc':
    PLATFORM    = 'gcc'
    EXEC_PATH   = os.getenv('RTT_EXEC_PATH') or os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        '..', '..', 'tools', 'toolchain',
        'riscv64-linux-musleabi_for_x86_64-pc-linux-gnu', 'bin'
    )
else:
    print('Please use GNU GCC toolchain!')
    exit(0)

BUILD = 'release'

if PLATFORM == 'gcc':
    # Note: toolchain is riscv64-unknown-linux-gnu- but uses musl libc
    PREFIX   = os.getenv('RTT_CC_PREFIX') or 'riscv64-unknown-linux-musl-'
    CC       = PREFIX + 'gcc'
    CXX      = PREFIX + 'g++'
    AS       = PREFIX + 'gcc'
    AR       = PREFIX + 'ar'
    LINK     = PREFIX + 'gcc'
    TARGET_EXT = 'elf'
    SIZE     = PREFIX + 'size'
    OBJDUMP  = PREFIX + 'objdump'
    OBJCPY   = PREFIX + 'objcopy'

    # K3 (SpacemiT X100 cores): RV64GCV = RV64IMAFDCV + AIA
    # G = IMAFD (base + multiply + atomic + float + double)
    # C = compressed instructions
    # V = vector extension
    # smaia/ssaia = Advanced Interrupt Architecture
    # zicbom = Cache Block Management Operations
    # zbb = Basic bit-manipulation (ctz/clz/cpop/andn/orn/...)
    DEVICE   = ' -mcmodel=medany -march=rv64imafdcv_zbb_zicsr_zifencei_zicbom -mabi=lp64d '
    CFLAGS   = (DEVICE +
                '-ffreestanding '
                '-fno-common '
                '-ffunction-sections '
                '-fdata-sections '
                '-fstrict-volatile-bitfields '
                '-fdiagnostics-color=always '
                '-Wno-cpp '
                '-I' + RTT_ROOT + '/components/libc/compilers/musl ')
    AFLAGS   = ' -c' + DEVICE + ' -x assembler-with-cpp -D__ASSEMBLY__ '
    LFLAGS   = (DEVICE +
                ' -nostartfiles'
                ' -Wl,--gc-sections,-Map=rtthread.map,-cref,-u,_start'
                ' -T link_smart.lds'
                ' -lsupc++ -lgcc -static')
    CPATH    = ''
    LPATH    = ''

    if BUILD == 'debug':
        CFLAGS += ' -O0 -ggdb -fvar-tracking'
        AFLAGS += ' -ggdb'
    else:
        # Release build. Keep DWARF debug info (-ggdb) so crash backtraces
        # still resolve; it lives in the ELF only and is stripped from the
        # objcopy'd rtthread.bin.
        # GCC >= 12 auto-vectorizes at -O2, emitting RVV instructions into
        # early boot code (init_bss, scheduler init, ...). _start clears
        # sstatus.VS before entering C, so those instructions trap as
        # illegal instructions. Keep the kernel scalar.
        CFLAGS += ' -O2 -ggdb -fvar-tracking -fno-tree-vectorize -fno-tree-slp-vectorize'
        AFLAGS += ' -ggdb'

    CXXFLAGS = CFLAGS

DUMP_ACTION = OBJDUMP + ' -D -S $TARGET > rtthread.asm\n'
POST_ACTION = OBJCPY + ' -O binary $TARGET rtthread.bin\n' + SIZE + ' $TARGET\n'
