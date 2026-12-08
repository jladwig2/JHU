; Keypad/Display Action Program
; 520.349 Microprocessor Lab I
; Jacob Ladwig
; 12/15/26
;
; Reads new keypad presses via new_key, sounds an 800 Hz
; chirp on PB0, converts the key to 7-segment encoding,
; and scrolls digits right-to-left.
;
	segment code			;flash ROM from 0000-0FFFh
	org 0
	dw 0ffffh			;options bytes at 0000/0001
	dw start			;reset vector at 0002/0003

	include ioZ8.asm		;get I/O routines

start:	
	srp #00h			;Register Pointer at bottom of RAM
	ldx sph,#4
	ldx spl,#0			;set SP to 400h, RAM is from 000-3FF
	
	;portA config
	ldx PortA_addr,#2				;select alt function sub-reg
	ldx PortA_control,#00000000b 	;set PA0-7 as I/O for LEDs
	ldx PortA_addr,#1				;select data direction sub-reg
	ldx PortA_control,#00000000b	;DDSR, make it all output
	ldx PortA_addr,#0				;done working on PortA config
	
	;portB config
	ldx PortB_out,#00000000b		;pre-load PB0 off
	ldx PortB_addr,#2				;select alt function sub-reg
	ldx PortB_control,#00000000b 	;set all as I/O
	ldx PortB_addr,#1				;select data direction sub-register
	ldx PortB_control,#00000000b	;make DDSR all output
	ldx PortB_addr,#0				;done working on PortB config
	
	;portC config
	ldx PortC_out,#00000001b		;/input_strobe high
	ldx PortC_addr,#1				;select data direction sub-reg
	ldx PortC_control,#00000000b	;make DDSR all output
	ldx PortC_addr,#0				;done working on PortC config

	ld r0,#00000000b		;disable digit sink
	call sink_latch
;
; Blank all digits then loop updates while waiting on new_key
;
begin:
	clr digit0
	clr digit1
	clr digit2
	clr digit3
	clr digit4
	clr digit5
	clr digit6
	clr digit7
scroll_loop:
	call new_key
	call ascii_7seg
	push r0
	ld r0,#50
	call tone
	pop r0
	call scroll_left
	jp scroll_loop
;
; Updates 7_seg digits by shifting left; r0 into rightmost
;
scroll_left:
	ld digit7,digit6
	ld digit6,digit5
	ld digit5,digit4
	ld digit4,digit3
	ld digit3,digit2
	ld digit2,digit1
	ld digit1,digit0
	ld digit0,r0
	ret
;
; Sound a 800 Hz tone for r0 cycles.
; Requires PB0 wired from J9 pin 2 to the audio amp input (J17 pin 9).
;
; Destroys r0
;
tone:
	orx PortB_out,#00000001b	;sound tone
	call tone_delay
	andx PortB_out,#11111110b	;tone off
	call tone_delay
	djnz r0,tone
	ret
tone_delay:
	push r1					;inner loop counter
	push r2					;outer loop counter
	ld r2,#56d
tone_outer:
	ld r1,#65d
tone_inner:
	djnz r1,tone_inner		;[3] or [2] on exit
	nop						;[1] per, 6 total
	nop
	nop
	nop
	nop
	nop
	djnz r2,tone_outer		;[3] or [2] on exit
	pop r2
	pop r1
	ret
	
	end
