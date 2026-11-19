; Traffic Signal Code
; 520.349 Microprocessor Lab I
; Jacob Ladwig
; 11/17/26
;
;Moves through traffic signals in a fixed sequence, reading from
;switch0 to determine whether there are cars waiting on the side
;street. High means cars are present. 

	$pagewidth(132)		;change this for your font, etc.
	$pagelength(80)		;change this for your font, etc.

;
; put variables here
;
	dseg at 2Dh			;Data Segment above Bank 0
	org 2Dh				;RAM above all register Banks and io51.asm var's
led_data: 
  ds 1				;data space for 1 byte

	org 60h				;higher in RAM
stack:	ds 32				;ample room, works up

	cseg				;Code Segment (ROM)
	org 0				;start of flash and reset address
	jmp start

	$include (8051F330.INC)	;this include file brings in SFR definitions
	$include (io51.asm)	;this include file brings in I/O subroutines

start:
  anl pca0md,#10111111b		;disable watchdog timer
	mov xbr1,#01000000b		  ;enable i/o pins through crossbar
	mov p0,#00111110b		    ;disable Scan_Source, Scan_Sink,
					                ; /Input_Strobe, Output_Strobe
	mov p0mdout,#11001111b  ;these bits push/pull
	mov sp,#stack-1			    ;initialize SP (it increments)
	mov DPTR, #Gr           ;init state

main:
  ;read and display pattern
	clr A
	movc A, @A+DPTR		;this is just DPTR, which is whatever state addr
	call leds

	;wait and poll
	mov A, #5					;offset for delay cycles
	movc A, @A+DPTR		;now A has correct value for signal
	call delay

	call input				;read switches/keypad
	jb acc.0,cars		  ;switch 0 = 1, cars present

	;otherwise, no cars:
	mov R0, #1				;need 1 byte offset to get beyond pattern byte
	jmp next_state

cars:
  mov R0, #3				;need 3 byte offset for pattern + addr1

  ;get target address and update DPTR
	;we read addresses here, so need High/Low workspace
	;using R6 and R7 as scratch/workspace regs
next_state:
  mov A, R0
	movc A,@A+DPTR
  mov R6, A					;save high byte

	inc R0						;new offset for low byte
	mov A, R0
	movc A, @A+DPTR
	mov R7, A

	;new DPTR
	mov DPH, R6
	mov DPL, R7

	jmp main

; Delay 0.5 seconds, A times
delay:
  jz delay_done     	;A = 0, exit
delay_half_sec:
  mov  R7, #12    	  ;outer multiplier
delay0:
  mov  R6, #0     	
delay1:
  mov  R5, #0     	
delay2:
  djnz R5, delay2   ;256 * 2 cycles
  djnz R6, delay1   ;256 * (512 + 2) cycles
  djnz R7, delay0   ;12 * ~131,586 cycles = ~1,579,000 cycles (~0.51s)
  djnz ACC, delay_half_sec ; Repeat A times
delay_done:
    ret


; State Table
;
; GYR is main, gyr is side
; Pattern is GYR00gyr
; Order is pattern, next address if no car detected,
; next address if car detected, 0.5s delay cycles

  ;Greens
Gr:
  db 10000001b
	dw Gr
	dw Yr
	db 10
Rg:
  db 00100100b
	dw Ry
	dw Rg
	db 4

  ;Yellows
Yr:
  db 01000001b
	dw Rr_to_side
	dw Rr_to_side
	db 2
Ry:
  db 00100010b
	dw Rr_to_main
	dw Rr_to_main
	db 2

  ;Reds
Rr_to_side:
  db 00100001b
	dw Rg
	dw Rg
	db 2
Rr_to_main:
  db 00100001b
	dw Gr
	dw Gr
	db 2




