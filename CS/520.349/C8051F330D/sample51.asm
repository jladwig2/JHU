; Sample Code for the C8051F330D to get you started
;

	$pagewidth(132)		;change this for your font, etc.
	$pagelength(80)		;change this for your font, etc.

;
; put variables here
;
	dseg at 2Dh			;Data Segment above Bank 0
	org 2Dh				;RAM above all register Banks and io51.asm var's
led_data: ds 1				;data space for 1 byte

	org 60h				;higher in RAM
stack:	ds 32				;ample room, works up

	cseg				;Code Segment (ROM)
	org 0				;start of flash and reset address
	jmp start

	$include (8051F330.INC)	;this include file brings in SFR definitions
	$include (io51.asm)	;this include file brings in I/O subroutines

start:	anl pca0md,#10111111b		;disable watchdog timer
	mov xbr1,#01000000b		;enable i/o pins through crossbar
	mov p0,#00111110b		;disable Scan_Source, Scan_Sink,
					; /Input_Strobe, Output_Strobe
	mov p0mdout,#11001111b		;these bits push/pull
	mov sp,#stack-1			;initialize SP (it increments)
	jmp sample			;go to your code

;
; Put your code here
;
sample:	mov a,#00001000b	;activate "27BF" keypad column
	call digit
	mov r0,#led_data	;point to led_data in RAM
	mov @r0,#0		;register indirect addressing

loop:	mov r7,#4
delay0:	mov r6,#0
delay1:	mov r5,#0
delay2:	djnz r5,delay2
	djnz r6,delay1
	djnz r7,delay0
	call input				;read switches/keypad
	jb acc.0,right		;switch 0 = 1, shift right
;
;here to shift left
;
	rlc a					;get bit 7 = "D" (for Data) to Carry
	mov a,@r0			;led_data to A
	rlc a					;shift left with Data to bit 0
	jmp finish		;write it
;
;here to shift right
;
right:	rlc a				;get bit 7 = "D" (for Data) to Carry
	mov a,@r0					;led_data to A
	rrc a							;shift right with Data to bit 0
finish:	mov @r0,a		;store it to led_data
	push acc
  mov a,#15d
	call tone
	pop acc
	call leds		;display it
	jmp loop		;start over

;Sound a 800 Hz tone for A cycles.
;Requires audio jumper set to b2, not b3.
;
;Destorys A
;
tone:		setb p0.2								;set audio bit to drive amp
				call tone_delay
				clr p0.2								;clr audio bit to stop driving
				call tone_delay					;make waveform
				djnz acc,tone
				ret											;back to top if not done, otherwise ret
tone_delay:		;target is 1902 cycles
				push 06h												;[2] r6 is inner loop counter
				push 07h												;[2] r7 outer loop counter
				mov r7,#29d											;[2]
tone_outer_loop:
				mov r6,#19d											;[2]
tone_inner_loop:
				djnz r6,tone_inner_loop					;[3]
				nop
				nop
				nop															;pad 29 * num nop additional cycles 
				nop
				nop
				nop
				djnz r7,tone_outer_loop					;[3]
				pop 07h
				pop 06h
				ret

	end