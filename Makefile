TARGET	= rtos.elf

PORT	= /dev/ttyUSB0
BAUDRATE= 115200
ESPTOOL	?= esptool.py

CC_DIR	?= ${HOME}/.esp/tools/xtensa-lx106-elf/bin
OBJDUMP	= $(CC_DIR)/xtensa-lx106-elf-objdump
CC	= $(CC_DIR)/xtensa-lx106-elf-gcc
CXX	= $(CC_DIR)/xtensa-lx106-elf-g++
CFLAGS	= \
	-Os \
	-g \
	-Wpointer-arith \
	-Wl,-EL \
	-nostdlib \
	-mlongcalls \
	-mtext-section-literals \
	-ffunction-sections \
	-fdata-sections \
	-fno-builtin-printf \
	-fno-jump-tables \
	-fno-guess-branch-probability \
	-freorder-blocks-and-partition \
	-fno-cse-follow-jumps \
	-Wall

LD_DIR	= ./ld
LD_FILE	= $(LD_DIR)/app.ld
LFLAGS	= \
	-nostdlib \
	-Wl,--no-check-sections \
	-Wl,-static \
	-Wl,--gc-sections \
	-L$(LD_DIR) \
	-T$(LD_FILE)

INC	= -I./lib

CSRCS	?= $(wildcard *.c ./user/*.c)
CXXSRCS	?= $(wildcard *.cpp ./user/*.cpp)
ASRCs	?= $(wildcard *.s ./user/*.s)
ASRCS	?= $(wildcard *.S ./user/*.S)

ODIR	:= .output

OBJDIR	:= $(ODIR)/obj
OBJS	:= $(addprefix $(OBJDIR)/, $(notdir $(CSRCS:.c=.o))) \
	$(addprefix $(OBJDIR)/, $(notdir $(CXXSRCS:.cpp=.o))) \
	$(addprefix $(OBJDIR)/, $(notdir $(ASRCs:.s=.o))) \
	$(addprefix $(OBJDIR)/, $(notdir $(ASRCS:.S=.o)))

all: $(OBJDIR) $(ODIR)/$(TARGET)-0x00000.bin

$(ODIR)/$(TARGET)-0x00000.bin: $(ODIR)/$(TARGET)
	$(ESPTOOL) --chip esp8266 elf2image $<

$(ODIR)/$(TARGET): $(OBJS)
	make -C ./lib all
	$(CC) $(LFLAGS) -o $@ $^ -L./lib -lrtos


$(OBJDIR)/%.o: %.c
	$(CC) $(CFLAGS) $(INC) -o $@ -c $<

$(OBJDIR)/%.o: %.cpp
	$(CC) $(CFLAGS) $(INC) -o $@ -c $<

$(OBJDIR)/%.o: %.s
	$(CC) $(CFLAGS) $(INC) -o $@ -c $<

$(OBJDIR)/%.o: %.S
	$(CC) $(CFLAGS) $(INC) -D__ASSEMBLER__ -o $@ -c $<

$(OBJDIR)/%.o: user/%.c
	$(CC) $(CFLAGS) $(INC) -o $@ -c $<

$(OBJDIR)/%.o: user/%.cpp
	$(CC) $(CFLAGS) $(INC) -o $@ -c $<

$(OBJDIR)/%.o: user/%.s
	$(CC) $(CFLAGS) $(INC) -o $@ -c $<

$(OBJDIR)/%.o: user/%.S
	$(CC) $(CFLAGS) $(INC) -D__ASSEMBLER__ -o $@ -c $<

$(OBJDIR): $(ODIR)
	@mkdir -p $(OBJDIR)

$(ODIR):
	@mkdir -p $(ODIR)

.PHONY: all re clean flash monitor serial dump tests emu-tests clean_tests

flash: $(ODIR)/$(TARGET)-0x00000.bin
	$(ESPTOOL) -c esp8266 -p $(PORT) -b $(BAUDRATE) \
	write_flash 0x00000 $<

serial:
	arduino-cli monitor -p $(PORT) -c baudrate=$(BAUDRATE)

clean:
	rm -rf $(ODIR)/
	make -C ./lib clean

re: clean all

dump: $(ODIR)/$(TARGET)
	$(OBJDUMP) -d $< > rtos.dump

TCC	= gcc
TCXX	= g++
TCFLAGS = \
	-DUNIT_TESTS \
	-m32 \
	-g \
	-Wall \
	-Wextra \
	$(INC)

TCXXFLAGS = $(TCFLAGS)
TLFLAGS = -m32
TTARGET = exec_tests
TDIR = ./tests
TCSRCS	?= $(wildcard $(TDIR)/*.c)
TCXXSRCS	?= $(wildcard $(TDIR)/*.cpp)
TASRCs	?= $(wildcard $(TDIR)/*.s)
TASRCS	?= $(wildcard $(TDIR)/*.S)

TOBJDIR	:= $(TDIR)/obj
TOBJS	:= $(addprefix $(TOBJDIR)/, $(notdir $(TCSRCS:.c=.o))) \
	$(addprefix $(TOBJDIR)/, $(notdir $(TCXXSRCS:.cpp=.o))) \
	$(addprefix $(TOBJDIR)/, $(notdir $(TASRCs:.s=.o))) \
	$(addprefix $(TOBJDIR)/, $(notdir $(TASRCS:.S=.o)))

$(TDIR)/$(TTARGET): $(TOBJS)
	make -C ./lib tests
	$(TCC) $(TLFLAGS) -o $@ $^ -L./lib -lrtos_tests 

$(TOBJDIR)/%.o: $(TDIR)/%.c
	$(TCC) $(TCFLAGS) -o $@ -c $<

$(TOBJDIR)/%.o: $(TDIR)/%.cpp
	$(TCXX) $(TCXXFLAGS) -o $@ -c $<

$(TOBJDIR)/%.o: $(TDIR)/%.s
	$(TCC) $(TCFLAGS) -o $@ -c $<

$(TOBJDIR)/%.o: $(TDIR)/%.S
	$(TCC) $(TCFLAGS) -D__ASSEMBLER__ -o $@ -c $<

$(TOBJDIR):
	@mkdir -p $(TOBJDIR)

tests: $(TOBJDIR) $(TDIR)/$(TTARGET)
	$(TDIR)/$(TTARGET)

EDIR	:= $(TDIR)/emu
EBUILD	:= $(ODIR)/emu
ETESTS	= $(patsubst $(EDIR)/%.c,$(EBUILD)/%.elf,$(wildcard $(EDIR)/test_*.c))

# Note: The library is cleaned first since its objects do not track header changes.
emu-tests:
	$(MAKE) clean
	$(MAKE) $(OBJDIR) $(ODIR)/$(TARGET)
	mkdir -p $(EBUILD)
	$(MAKE) $(ETESTS)
	CC_DIR=$(CC_DIR) sh $(EDIR)/run_tests.sh $(ODIR)/$(TARGET) $(ETESTS)

$(EBUILD)/%.elf: $(EDIR)/%.c $(EDIR)/emu_lib.h start.c
	$(CC) $(CFLAGS) $(INC) $(LFLAGS) -o $@ start.c $< -L./lib -lrtos

clean_tests:
	rm -rf $(TOBJDIR) $(TDIR)/$(TTARGET)
	make -C ./lib clean_tests

fclean: clean clean_tests
