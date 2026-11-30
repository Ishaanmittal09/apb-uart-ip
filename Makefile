IVERILOG ?= iverilog
VVP      ?= vvp
GTKWAVE  ?= gtkwave

RTL_SRCS = rtl/sync_fifo.v rtl/uart_baud_gen.v rtl/uart_tx.v rtl/uart_rx.v rtl/apb_uart.v
TB_SRC   = tb/tb_apb_uart.v
SIM_OUT  = build/apb_uart.vvp
VCD_OUT  = apb_uart.vcd

.PHONY: all sim lint wave clean

all: sim

sim:
	@mkdir -p build
	$(IVERILOG) -g2012 -Wall -o $(SIM_OUT) $(RTL_SRCS) $(TB_SRC)
	$(VVP) $(SIM_OUT)

lint:
	@mkdir -p build
	$(IVERILOG) -g2001 -Wall -tnull $(RTL_SRCS)

wave: sim
	$(GTKWAVE) $(VCD_OUT) &

clean:
	rm -rf build $(VCD_OUT)
