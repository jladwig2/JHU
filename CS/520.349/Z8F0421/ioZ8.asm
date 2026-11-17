	nolist

; I/O Routines for the Zilog Z8F0421 microcontroller
;
; ioZ8.asm
;

PortA_addr:	equ 0fd0h
PortA_control:	equ 0fd1h
PortA_in:	equ 0fd2h
PortA_out:	equ 0fd3h
PortB_addr:	equ 0fd4h
PortB_control:	equ 0fd5h
PortB_in:	equ 0fd6h
PortB_out:	equ 0fd7h
PortC_addr:	equ 0fd8h
PortC_control:	equ 0fd9h
PortC_in:	equ 0fdah
PortC_out:	equ 0fdbh

	segment near_data
	org 10h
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

	segment code

; Output R0 to Segment Source Latch
;
; Destroys nothing
;
seg_latch:
	ldx PortA_out,r0		;r0 to bus
	ldx PortB_out,#00000010b	;Scan_Source to 1
	call bus_delay
        ldx PortB_out,#00000000b	; and now 0
	call bus_delay
        ret

; Output R0 to Digit Sink Latch
;
; Destroys nothing
;
sink_latch:
	ldx PortA_out,r0		;r0 to bus
	ldx PortB_out,#00000001b	;Scan_Sink to 1
	call bus_delay
        ldx PortB_out,#00000000b	; and now 0
	call bus_delay
        ret

; Input 8 bits to R0
;
; Destroys nothing, returns PA to output mode
;
input:	ldx PortA_control,#11111111b	;PA now input
	ldx PortC_out,#00000000b	;/input_strobe low
	call bus_delay
	ldx r0,PortA_in			;read bus to r0
	ldx PortC_out,#00000001b	;/input_strobe high
	ldx PortA_control,#00000000b	;PA now output
	call bus_delay
	ret

; Delay about 10 microseconds
;
; Destroys:  nothing
;
bus_delay:
	push r0
	ld r0,#30
bus_delay_1:
	djnz r0,bus_delay_1		;requires 6 cycles
	pop r0
	ret

; Scan the 7-segment displays and the keyboard
; Output Digit0-Digit7 to rightmost-leftmost display digits one time.
; Overwrite kbd0-kbd1 with 1=key depressed, 0=key released for:
;  kbd0: C 8 4 0 D 9 5 1
;  kbd1: E A 6 2 F B 7 3
; just gets one sample
;
; takes 10 ms.
;
; Destroys nothing
;
scan:   push r0                         ;save r0
        push r1                         ;save r1
        push r2                         ;save r2
        ld r1,#00000001b    		;r1 is io_scan_digit, start with digit 0
        ld r2,#digit0			;r2 is digit pointer
scan_loop:
        ld r0,@r2                       ;retrieve segment code for this digit
        call seg_latch                  ;send it to the segment latch
        ld r0,r1			;io_scan_digit to r0
        call sink_latch                 ;activate one digit
        call digit_delay
        tm r1,#00001111b		;io_scan_digit AND lower nibble
        jr z,scan_next                  ;no, don't need to read keyboard
        call input                      ;read keyboard row
        and r0,#11110000b               ;just the row bits, please
        btjz 0,r1,scan_loop1		;io_scan_digit <> bit 0
                                        ;here for digit0, read column 1
        ld kbd0,r0                      ;kbd column 1 now in upper kbd0
scan_loop1:
        btjz 1,r1,scan_loop2		;io_scan_digit <> bit 1
                                        ;here for digit1, read column 2
        swap r0                         ;swap upper/lower nibbles
        or kbd0,r0                      ;or it in with column 1 data and update lower kbd0
scan_loop2:
        btjz 2,r1,scan_loop3		;io_scan_digit <> bit 2
                                        ;here for digit2, read column 3
        ld kbd1,r0                      ;kbd column 3 now in upper kbd1
scan_loop3:
        btjz 3,r1,scan_next
                                        ;here for digit3, read column 4
        swap r0                         ;swap upper/lower nibbles
        or kbd1,r0                      ;or it in with column 3 data and update lower kbd1
scan_next:
        clr r0                          ;turn off
        call sink_latch                 ;current sink
        inc r2                          ;advance digit pointer
        rl r1               		;advance to the next digit in io_scan_digit
        jr nc,scan_loop                 ;not done digit7 yet
        pop r2                          ;restore r2
        pop r1                          ;restore r1
        pop r0                          ;restore r0
        ret

; Delay about 1248 microseconds
;
; Destroys:  nothing
;
digit_delay:
	push r0
	push r1
	ld r1,#high(3833)
	ld r0,#low(3833)
digit_delay_1:
	djnz r0,digit_delay_1		;6 cycles
	djnz r1,digit_delay_1
	pop r1
	pop r0
	ret

; Convert ASCII input in r0 to best 7-seg display code in r0
; If input not found in table, exit with 00 for blank display
;
; preserves all
;
; The search table consists of two-byte entries:
;  the first byte is the ASCII value to display or hex 00-0F;
;  the second byte is the 7-segment code which best displays it.
;  bit code = .GFEDCBA, where A-G are the segments
;  and .= right-hand decimal point.
;  Table ends with 80h.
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
        db 'H',01101100b
        db 'I',00000100b
        db 'J',00001111b
        db 'K',01101110b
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
        db 'Y',01110010b
        db 'Z',01011111b
        db 80h                   ;end marker

ascii_7seg:
        push r1
        push r2
        push r3
        ld r2,#high(ascii_table)
        ld r3,#low(ascii_table)
ascii_7seg_search:
        ldc r1,@rr2             ;read table entry with r2/r3 pointer to r1
        btjz 7,r1,ascii_7seg1   ;not table end
        clr r0                  ;0 to a for blank
        jr ascii_7seg_exit
ascii_7seg1:
        cp r0,r1                ;char in r0 matches table entry in r1?
        jr eq,ascii_7seg_found  ;yes!
        incw rr2                ;no match, advance to
        incw rr2                ;next table entry
        jr ascii_7seg_search
ascii_7seg_found:
	incw rr2		;point to next table value
        ldc r0,@rr2             ;read value from next address
ascii_7seg_exit:
        pop r3
        pop r2
        pop r1
        ret

; Get current keyboard depression to r0
;  exit with FF for no depressions
;  otherwise with 00-0F
;
; If more than one key depressed returns with the rightmost of:
;  E A 6 2 F B 7 3 C 8 4 0 D 9 5 1
;
; Destroys nothing but exits with flags updated for the result
;
keyboard:
        ld r0,kbd0
        or r0,kbd1
        jr ne,keyboard_depression ;at least one key is currently depressed
keyboard_nothing:
        ld r0,#0ffh             ;no depressions
	tm r0,#0ffh		;update flags
        ret
keyboard_depression:
	push r1
	push r2
        ld r1,#16	        ;bit counter
        ld r2,#1	        ;1 key code
        ld r0,kbd0              ;keys C 8 4 0 D 9 5 1
keyboard2:
        srl r0
        jr nc,keyboard3         ;not this key
        ld r0,r2                ;have key, exit with its key code
	tm r0,#0ffh		;update flags
	pop r2
	pop r1
        ret
keyboard3:
        add r2,#4               ;next row value
        dec r1		        ;decrement bit counter
        cp r1,#12               ;finished column1?
        jr ne,keyboard5         ;no
        clr r2		        ;0 key code
keyboard4:
        jr keyboard2            ;handle next nibble
keyboard5:
        cp r1,#8                ;finished column2?
        jr ne,keyboard6         ;no
        ld r0,kbd1              ;keys E A 6 2 F B 7 3
        ld r2,#3                ;3 key code
        jr keyboard4
keyboard6:
        cp r1,#4                ;finished column3?
        jr ne,keyboard4         ;no
        ld r2,#2                ;2 key code
        jr keyboard4

;Scan display until key release and new depression
;return with new key in R0 (00-0F)
;
; Destroys nothing
;
new_key:call scan
        call keyboard
        jr pl,new_key            ;key still depressed, wait
new_key1:
        call scan
        call keyboard
        jr mi,new_key1           ;no key depressed, wait
        ret                      ;okay, return with new key in R0

; Delay about 10 milliseconds
;
; Destroys:  nothing
;
delay10ms:
	push r0
	push r1
	ld r1,#high(30720)
	ld r0,#low(30720)
delay10ms_1:
	djnz r0,delay10ms_1	;6 cycles
	djnz r1,delay10ms_1
	pop r1
	pop r0
	ret

	list
