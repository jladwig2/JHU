; LED Motion Program
; 520.349 Microprocessor Lab I
; Jacob Ladwig
; 12/15/26
;
; Desc
;
	PortA_addr:		equ 0fd0h
	PortA_control:	equ 0fd1h
	PortA_in:		equ 0fd2h
	PortA_out:		equ 0fd3h
	PortB_addr:		equ 0fd4h
	PortB_control:	equ 0fd5h
	PortB_in:		equ 0fd6h
	PortB_out:		equ 0fd7h
	PortC_addr:		equ 0fd8h
	PortC_control:	equ 0fd9h
	PortC_in:		equ 0fdah
	PortC_out:		equ 0fdbh

	segment code		;flash ROM from 0000-0FFFh
	org 0
	dw 0ffffh			;options bytes at 0000/0001
	dw start			;reset vector at 0002/0003

start:	
	srp #00h			;Register Pointer at bottom of RAM
	ldx sph,#4
	ldx spl,#0			;set SP to 400h, RAM is from 000-3FF
	
	;portA config for LEDs
	ldx PortA_out,#11111111b		;pre-load LEDs off
	ldx PortA_addr,#2				;select alt function sub-reg
	ldx PortA_control,#00000000b 	;set PA0-7 as I/O for LEDs
	ldx PortA_addr,#1				;select data direction sub-reg
	ldx PortA_control,#00000000b	;DDSR, make it all output
	ldx PortA_addr,#0				;done working on PortA config
	
	;portB config for Audio (we only need PB0)
	ldx PortB_out,#00000000b		;pre-load PB0 off
	ldx PortB_addr,#2				;select alt function sub-reg
	ldx PortB_control,#11111110b 	;set PB0 as I/O
	ldx PortB_addr,#1				;select data direction sub-register
	ldx PortB_control,#11111110b	;make DDSR PB0 output
	ldx PortB_addr,#0				;done working on PortB config
	
;
; Rotate with delay
;
begin:
	scf						;need C = 1 so only one 0 is in rotation
	ld r0,#01111111b		;Leftmost LED on
shift_loop:
	ldx PortA_out,r0		;update LEDs
	
	;Now delay before next update
shift_delay:
	push r1
	push r2
	push r3
	ld r3,#22d
delay0: 
	ld r2,#0
delay1:
	ld r1,#0
delay2: 
	djnz r1,delay2
	djnz r2,delay1
	djnz r3,delay0
	pop r3
	pop r2
	pop r1

	rrc r0					;new pattern in r0
	
	;Now, if C is not set, sound the tone and RRC again
	jp C,next
sound:
	rrc r0
	push r0
	ld r0,#50
	call tone				;does not modify C so we don't need scf
	pop r0
next:
	jp shift_loop
	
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