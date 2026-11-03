	$nolist

; io51.asm (for 8051)
;

;
; put variables here
;
	dseg at 8h			;Data Segment above Bank 0
	org 20h				;RAM above all register Banks
digit0:	ds 1
digit1:	ds 1
digit2:	ds 1
digit3:	ds 1
digit4:	ds 1
digit5:	ds 1
digit6:	ds 1
digit7:	ds 1
kbd0:	ds 1
kbd1:	ds 1
io_scan_digit: ds 1
io_temp_a: ds 1
io_temp_b: ds 1

	cseg				;Code Segment (ROM)

; I/O subroutines
;
;bit      7          6      5   4        3         2      1          0
;P0  Scan_Source Scan_Sink  -   -  /Input_Strobe Audio2 Audio3 Output_Strobe
;P1      b7         b6     b5  b4        b3       b2      b1        b0 
;

; Output A to LEDs
;
; Destroys nothing
;
leds:	mov p1mdout,#11111111b	;make bus push/pull
	mov p1,a		;p1 is the bus
        setb p0.0		;Output_Strobe to 1
	call bus_delay
        clr p0.0		; and now 0
	call bus_delay
        mov p1mdout,#0		;stop bus push/pull
	ret

;Output A to Segment Source Latch
;
; Destroys nothing
;
seg:	mov p1mdout,#11111111b	;make bus push/pull
	mov p1,a		;p1 is the bus
        setb p0.7		;Scan_Source to 1
	call bus_delay
        clr p0.7		; and now 0
	call bus_delay
        mov p1mdout,#0		;stop bus push/pull
	ret

;Output A to Digit Sink Latch
;
; Destroys nothing
;
digit:  mov p1mdout,#11111111b	;make bus push/pull
	mov p1,a		;p1 is the bus
        setb p0.6		;Scan_Sink to 1
	call bus_delay
        clr p0.6		; and now 0
	call bus_delay
        mov p1mdout,#0		;stop bus push/pull
	ret

; Input 8 bits to A
;
; Destroys nothing
;
input:  mov p1mdout,#0		;stop bus push/pull
	mov p1,#11111111b	;p1 now all input
        clr p0.3		;lower /Input_Strobe
	call bus_delay
        mov a,p1		;read b7 b6 b5 b4 b3 b2 b1 b0
        setb p0.3		;release (raise) /Input_Strobe
	call bus_delay
        ret

; Scan the 7-segment displays and the keyboard
; Output Digit0-Digit7 to rightmost-leftmost display digits one time.
; Overwrite kbd0-kbd1 with 1=key depressed, 0=key released for:
;  kbd0: C 8 4 0 D 9 5 1
;  kbd1: E A 6 2 F B 7 3
; just gets one sample
;
; takes about 10 ms.
;
; Destroys A, 
;
scan:   mov a,r0
	push acc                        ;save R0
	mov io_scan_digit,#00000001b    ;start with digit 0
        mov r0,#digit0
scan_loop:
        mov a,@r0                       ;retrieve segment code for this digit
        call seg                     	;send it to the segment latch
        mov a,io_scan_digit
        call digit                      ;activate one digit
        call digit_delay
        mov a,#00001111b                ;now check if at digits 3-0
        anl a,io_scan_digit
        jz scan_next                    ;no, don't need to read keyboard
        call input                      ;read keyboard row
        anl a,#11110000b                ;just the row bits, please
        jnb io_scan_digit.0,scan_loop1
                                        ;here for digit0, read column 1
        mov kbd0,a                      ;kbd column 1 now in upper kbd0
scan_loop1:
        jnb io_scan_digit.1,scan_loop2
                                        ;here for digit1, read column 2
        swap a                          ;swap upper/lower nibbles
        orl kbd0,a                      ;or it in with column 1 data
                                	;and update lower kbd0
scan_loop2:
        jnb io_scan_digit.2,scan_loop3
                                        ;here for digit2, read column 3
        mov kbd1,a                      ;kbd column 3 now in upper kbd1
scan_loop3:
        jnb io_scan_digit.3,scan_next
                                        ;here for digit3, read column 4
        swap a                          ;swap upper/lower nibbles
        orl kbd1,a                      ;or it in with column 3 data
                                	;and update lower kbd1
scan_next:
        clr a                           ;turn off
        call digit                      ;current sink
        inc r0                          ;advance digit pointer
        clr c                           ;carry is about to go into bit 0
	mov a,io_scan_digit
        rlc a                		;advance to the next digit
	mov io_scan_digit,a
        jnc scan_loop                   ;not done digit7 yet
        pop acc
        mov r0,a                        ;restore R0
        ret

; Delay about 1125 microseconds
; so as to meet the 150 ma. spec for the display digit led's
;
; Destroys A
;
digit_delay:
	mov a,r2
	push acc		;save R2
	mov a,#high(1148)+1
	mov r2,#low(1148)
digit_delay_loop:
	djnz r2,digit_delay_loop ;3 cycles
	djnz acc,digit_delay_loop
	pop acc
	mov r2,a		;restore R2
	ret

; Delay about 10 microseconds
;
; Destroys:  nothing
;
bus_delay:
	push acc
	mov a,#7
bus_delay_1:
	djnz acc,bus_delay_1	;requires 4 cycles
	pop acc
	ret

; Convert ASCII input in A to best 7-seg display code in A
; if input not found in table, exit with 00 for blank display
;
; Destroys: io_temp_a
;
; The search table consists of two-byte entries:
;  the first byte is the ASCII value to display or hex 00-0F;
;  the second byte is the 7-segment code which best displays it.
;  bit code = .GFEDCBA, where A-G are the segments
;  and .= right-hand decimal point.
;  Table ends with $80.
;
ascii_table:
        db 0,00111111b
        db 1,00000110b
        db 2,01011011b
        db 3,01001111b
        db 4,01100110b
        db 5,01101101b
        db 6,01111101b
        db 7,00000111b
        db 8,01111111b
        db 9,01101111b
        db 0Ah,01110111b
        db 0Bh,01111100b
        db 0Ch,00111001b
        db 0Dh,01011110b
        db 0Eh,01111001b
        db 0Fh,01110001b
        db '0',00111111b
        db '1',00000110b
        db '2',01011011b
        db '3',01001111b
        db '4',01100110b
        db '5',01101101b
        db '6',01111101b
        db '7',00000111b
        db '8',01111111b
        db '9',01101111b
        db 'A',01110111b
        db 'B',01111100b
        db 'C',00111001b
        db 'D',01011110b
        db 'E',01111001b
        db 'F',01110001b
        db 'G',00111101b
        db 'H',01110110b
        db 'I',00000100b
        db 'J',00011110b
        db 'K',01110000b
        db 'L',00111000b
        db 'M',00100011b
        db 'N',01010100b
        db 'O',01011100b
        db 'P',01110011b
        db 'Q',01100011b
        db 'R',01010000b
        db 'S',01101101b
        db 'T',00110001b
        db 'U',00111110b
        db 'V',00011100b
        db 'W',01001100b
        db 'X',00110110b
        db 'Y',01101110b
        db 'Z',01011111b
        db 80h                  ;end marker

ascii_7seg:
        push dpl
        push dph                ;save DPTR
	mov io_temp_a,a		;our input value now in temp1
        mov dptr,#ascii_table
ascii_7seg_search:
	clr a
	movc a,@a+dptr		;retrieve table entry to A
        jnb acc.7,ascii_7seg1   ;not at table end
        clr a                   ;0 to a for blank
        jmp ascii_7seg_exit
ascii_7seg1:
        cjne a,io_temp_a,ascii_7seg_next ;input value doesn't match table entry in A
	mov a,#1		;point to second byte in this entry
	movc a,@a+dptr		;retrieve it
ascii_7seg_exit:
        pop dph
        pop dpl                 ;restore DPTR
        ret
ascii_7seg_next:
        inc dptr                ;no match, advance to
        inc dptr                ;next table entry
        jmp ascii_7seg_search

; Get current keyboard depression to A
;  exit with FF for no depressions
;  otherwise with 00-0F
;
; If more than one key depressed returns with the rightmost of:
;  E A 6 2 F B 7 3 C 8 4 0 D 9 5 1
;
; Destroys io_temp_a, io_temp_b
;
keyboard:
        mov a,kbd0
        orl a,kbd1
        jnz keyboard_depression
keyboard_nothing:
        dec a                	;0FFh, no depressions
        ret
keyboard_depression:
        mov io_temp_b,#16       ;bit counter
        mov io_temp_a,#1        ;1 key code
        mov a,kbd0              ;keys C 8 4 0 D 9 5 1
keyboard2:
        rrc a
        jnc keyboard3           ;not this key
        mov a,io_temp_a         ;have key, exit with its key code
        ret
keyboard3:
        push acc
        mov a,io_temp_a         ;current key code
        add a,#4                ;next row value
        mov io_temp_a,a         ;new key code
        dec io_temp_b           ;decrement bit counter
        mov a,io_temp_b
        cjne a,#12,keyboard5    ;not finished column1
        mov io_temp_a,#0        ;0 key code
keyboard4:
        pop acc                 ;restore kbd bits being rotated
        jmp keyboard2           ;handle next nibble
keyboard5:
        cjne a,#8,keyboard6     ;not finished column2
        pop acc                 ;get rid of old rotating bits
        mov a,kbd1              ;keys E A 6 2 F B 7 3
        push acc                ;replace it with the new set
        mov io_temp_a,#3        ;3 key code
        jmp keyboard4
keyboard6:
        cjne a,#4,keyboard4     ;not finished column3
        mov io_temp_a,#2        ;2 key code
        jmp keyboard4

;Scan display until key release and new depression
;return with new key in A (00-0F)
;
; Destroys io_temp_a, io_temp_b
;
new_key:call scan
        call keyboard
        jnb acc.7,new_key       ;key still depressed, wait
new_key1:
        call scan
        call keyboard
        jb acc.7,new_key1       ;no key depressed, wait
        ret                     ;okay, return with new key in A

	$list