; Blank file for the Zilog Z8F0421 microcontroller
;

; Put variables in absolute RAM locations this way
; ORG to desired spot in 000-3FFh
; Access the data with an Extended Addressing "X" instruction
;
	segment far_data		;absolute RAM
	org 123h
var1:	ds 1
var2:	ds 1

; Put variables in the current RAM page this way
; The Register Pointer selects the page: x00-xFF, x=0-3
; ORG to desired spot in 00-0FFh
; Access the data with Register Addressing
; (not Working Register Addressing except for locations 00-0F)
; Remember that locations 00-0Fh here are actually R0-R15
;  if the upper nibble of the Register Pointer = 0
; i.e., ld r0,var3 copies the var3 RAM variable to R0
;
	segment near_data		;Page RAM
	org 23h
var3:	ds 1
;

	segment code			;flash ROM from 0000-0FFFh
	org 0
	dw 0ffffh			;options bytes at 0000/0001
	dw start			;reset vector at 0002/0003

	include ioZ8.asm		;get I/O routines

start:	srp #00h			;Register Pointer at bottom of RAM
	ldx sph,#4
	ldx spl,#0			;set SP to 400h, RAM is from 000-3FF
	ldx PortA_addr,#1		;select data direction sub-register
	ldx PortA_control,#00000000b	;DDSR, make it all output
	ldx PortB_addr,#1		;select data direction sub-register
	ldx PortB_control,#00000000b	;make DDSR all output
	ldx PortB_out,#00000000b	;scan_sink and scan_source low
	ldx PortC_addr,#1		;select data direction sub-register
	ldx PortC_control,#00000000b	;make DDSR all output
	ldx PortC_out,#00000001b	;/input_strobe high

	ld r0,#00000000b		;disable digit sink
	call sink_latch

;
; Replace what's below with your programs
;
begin:	
	ld r0,#8
	ldx PortA_out,r0		;r0 to bus
	ldx PortC_out,#00000011b   ;output_strobe
	ldx PortC_out,#00000001b
	
	
	jr begin
