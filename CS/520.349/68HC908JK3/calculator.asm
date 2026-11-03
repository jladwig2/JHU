; Decimal Calculator
; 520.349 Microprocessor Lab I
; Jacob Ladwig
; 11/03/26
;
; Computes a sum of two unsigned integers up to a maximum length of 
; BYTE_LENGTH * 2 digits. LSD is always rightmost on the 7-segment display,
; with keys 0-9 placing that respective digit as the new LSD, shifting all
; other digits left once. Keys A and B shift the viewing window left and right,
; respectively, provided there is anything to see in those directions. Key C
; is backspace, key D is clear, key E is '+', and key F is '='. The calculator
; supports chaining sums, with a + b = c + d = e + f = g (for example). 
;
        base !10
        pagewidth 127
;
; Variables
;
BYTE_LENGTH EQU 49
;
        org $8D                 ;ioJK3.asm uses RAM from $80-$8C
;
input1:	rmb BYTE_LENGTH
input2: rmb BYTE_LENGTH
active_buf:
		rmb 1					;0 for in1, 1 for in2, 2 for sum
display_ptr:
		rmb 1
;
        org $FFFE
        fdb start               ;Reset Vector
;
        include "ioJK3.asm"     ;provides input/output subroutines
;
; ioJK3.asm orgs its code to $EC00, the start of flash ROM
; Code here continues in memory at the end of the ioJK3.asm code
;
start:  
	mov #%00010000,ptb      	;all low except for /Input_Strobe
    mov #%00111110,ddrb     	;b1, b0, com inputs, others output
                                ;ptd is already in input mode from reset, no need to alter[
    bset 0,config1          	;disable Computer Operating Properly watchdog timer
    rsp                     	;initialize stack pointer to $00FF
    clra
    jsr digit               	;turn off current sink

	;clear all RAM blocks we will use
	ldhx #input1
init:	
	clr ,X
	aix #1
	cphx #{display_ptr + 1}
	blo init
	
	jsr display		   	   	 	;init display state
	lda #%00000000
	jsr leds
	clra
	
collect_input:
	;nop
	jsr new_key					;wait for input
	
	;now we cover our branching cases
	;these should be self-explanatory
	cmp #$09
	bls handle_digit
	
	cmp #$0A
	beq key_slide_left
	
	cmp #$0B
	beq key_slide_right
	
	cmp #$0C
	beq key_backspace
	
	cmp #$0D
	beq key_clear
	
	cmp #$0E
	beq key_plus
	
	jmp key_equals				;last case, no check needed
	
handle_digit:
	;check if we are at max digit capacity
	psha			 			;save raw digit
	
	;sum is completed, need to hit '+'
	lda active_buf
	cmp #2
	beq handle_digit_err
	
	;get the current input (1 or 2) base in H:X
	jsr get_active_base
	
	;bounds check that we have not filled input buffer
	lda {BYTE_LENGTH - 1},X
	and #$F0		   	   	    ;check upper nibble 
	bne handle_digit_err
	
	pula
	jsr shift_nibbles_left
	
	clr display_ptr		  		;window pinned to LSD if typing
	jsr display
	bra collect_input
	
handle_digit_err:
	pula
	jmp invalid_op
	
key_slide_left:
	;check capacity
	lda display_ptr
	cmp #{2*BYTE_LENGTH - 8}
	bhs invalid_op
	
	;check nonzero above display_ptr + 8 before sliding
	jsr check_msd
	beq invalid_op
	
	inc display_ptr
	jsr display
	bra collect_input

key_slide_right:
	;check boundary
	lda display_ptr
	beq invalid_op
	
	dec display_ptr
	jsr display
	bra collect_input
	
key_backspace:
	;check completed sum (no backspace in this case)
	lda active_buf
	cmp #2
	beq invalid_op
	
	bsr get_active_base
	
	;check empty (doesn't make sense to delete empty)
	bsr check_empty
	beq invalid_op
	
	jsr shift_nibbles_right
	
	jsr display
	bra collect_input
	
key_clear:
	;clear everything
	ldhx #input1
clr_loop:
	clr ,X
	aix #1
	cphx #{input2 + BYTE_LENGTH}
	blo clr_loop
	
	clr active_buf
	clr display_ptr
	jsr display
	jmp collect_input
	
key_plus:
	;check not already on input2 or sum
	lda active_buf
	beq plus_from_in1
	cmp #2
	beq plus_chained
	bra invalid_op
	
plus_from_in1:
	mov #1,active_buf
	clr display_ptr
	jsr display
	jmp collect_input
	
plus_chained:
   ;clear input1 to accept next operand
	ldhx #input1
clr_in1_loop:
   clr ,X
	aix #1
	cphx #{input1 + BYTE_LENGTH}
	blo clr_in1_loop
	
	clr active_buf
	clr display_ptr
	jsr display
	jmp collect_input
	
key_equals:
	lda active_buf
	cmp #2
	beq invalid_op				;should be completing input2
	
	jsr add
	mov #2,active_buf
	clr display_ptr
	jsr display
	jmp collect_input
	
invalid_op:
	lda #20
	jsr tone
	jmp collect_input
;
; Puts address of the base of the active buffer in H:X.
;
get_active_base:
	lda active_buf
	beq in1
	ldhx #input2
	rts
in1:	ldhx #input1
	rts
;
; Helper to check if the current buffer is empty. Scans using index register
; across BYTE_LENGTH bytes. Sets Z=1 if all zeros, Z=0 if any digits present.
;
check_empty:
	pshx
	pshh
	bsr get_active_base
	lda #BYTE_LENGTH
	psha			   			 ;1,sp = loop counter
chk_loop:
	lda ,X
	bne chk_not_empty
	aix #1
	dec 1,sp
	bne chk_loop

	pula
	pulh
	pulx
	clra
	rts
chk_not_empty:
    pula
	pulh
	pulx
	lda #1
	rts
;
; Checks if non-zero digits exist above (display_ptr + 8).
; Returns Z = 0 if valid to slide, otherwise Z = 1 means slide invalid.
;
check_msd:
	pshx
	pshh
	bsr get_active_base
	lda display_ptr
	add #8			;A = first nibble index above window
	lsra			;A = byte offset, Carry = odd nibble flag
	clrh
	psha			;save byte offset
	txa
	add 1,sp
	tax				;H:X now points to buffer byte at start offset
	pula			;A = byte offset
	
	;Remaining bytes to check = BYTE_LENGTH - byte offset
	psha
	lda #BYTE_LENGTH
	sub 1,sp
	sta 1,sp		;1,sp is the loop counter
	
	;Check first byte
	brset 0,display_ptr,cmsd_high_only
	lda ,X
	bne cmsd_found
	bra cmsd_next
	
cmsd_high_only:
	lda ,X
	and #$F0		;only top nibble is above window
	bne cmsd_found
	
cmsd_next:
	aix #1
	dec 1,sp
	beq cmsd_empty
	
cmsd_loop:
	lda ,X
	bne cmsd_found
	aix #1
	dec 1,sp
	bne cmsd_loop
	
cmsd_empty:
	pula
	pulh
	pulx
	clra			;Z=1 (all zero)
	rts
	
cmsd_found:
	pula
	pulh
	pulx
	lda #1			;Z=0
	rts
;
; Shifts the active buffer left by 1 nibble and inserts the new digit in the
; lower nibble of byte 0. This looks hard but really isn't that bad.
;
shift_nibbles_left:
	psha			;2,sp = incoming digit
	lda #BYTE_LENGTH
	psha			;1,sp = byte counter
	bsr get_active_base
snl_loop:
	lda ,X			;A = [old_high | old_low]
	nsa			;A = [old_low | old_high]
	psha			;1,sp = [old_low | old_high], 2,sp = count, 3,sp = incoming
	and #$F0		;A = [old_low | 0]
	ora 3,sp		;A = [old_low | incoming]
	sta ,X			;update byte in RAM
	pula			;A = [old_low | old_high]
	and #$0F		;A = [0 | old_high]
	sta 2,sp		;update incoming digit on stack
	aix #1			;next byte
	dec 1,sp		;byte counter decrement
	bne snl_loop		;continue if there is still work to do
	pula
	pula
	rts
;
; Counterpart to the helper above, shifts the active buffer right by 1 nibble
; and discards the lowest nibble, inserting 0 at the top. Used for backspace.
;
shift_nibbles_right:
	clra
	psha			;2,sp = incoming nibble (starts at 0)
	lda #BYTE_LENGTH
	psha			;1,sp = byte counter
	jsr get_active_base
	aix #{BYTE_LENGTH - 1}	;highest byte in active buffer
snr_loop:
	lda ,X			;A = [old_high | old_low]
	psha			;save old byte on stack
	nsa
	and #$0F
	ora 3,sp
	sta ,X
	
	pula			;A = [old_high | old_low]
	nsa			;A = [old_low | old_high]
	and #$F0		;A = [0 | old_high]
	sta 2,sp		;merge incoming top nibble
	
	aix #-1			;step down toward byte 0
	dec 1,sp
	bne snr_loop
	
	pula
	pula
	rts
	
; From this point on, all remaining subroutines are core operations in this program
;
; Add two completed buffers. We have to be careful to keep the carry bit from 
; being set in an iteration and used in the next iteration (this was an issue
; I spent quite some time finding).
;
add:	lda #BYTE_LENGTH
	psha			;1,sp = loop counter
	clc			;clear carry before starting addition
	clrh
	clrx
add_loop:
	lda input1,X
	adc input2,X		;add with carry
	daa			;fix A so sum nibbles are correct
	sta input2,X
	
	aix #1
	dec 1,sp
	bne add_loop
	
	pula
	rts
;
; Display wrapper to blank leading zeros after getting the 7-seg masks.
;
display:
	jsr eight_digits
	; If there are non-zero digits above the current window, don't blank
	; Otherwise, blank leading zeros
	jsr check_msd
	bne blank_done
	ldhx #digit7
blank_loop:
	lda ,X
	cmp #%00111111		;7-seg pattern for '0'
	bne blank_done		;stop at the first non-zero
	clr ,X			;overwrite with blank
	aix #-1
	cphx #digit0		;preserve digit0
	bne blank_loop
blank_done:
	rts
;
; Gets the ascii masks for the 7-seg display in each digit currently shown
; in the sliding window. Starts from lsd = display_ptr
;
eight_digits:
	lda display_ptr
	psha			;1,sp = running nibble ptr
	ldhx #digit0		;H:X points to target 7-seg display reg
eight_loop:
	lda 1,sp		;read current nibble ptr
	lsra			;A = byte offset; Carry = nibble select (0 = low)
	bcs get_high_nibble
get_low_nibble:
	bsr read_byte
	and #$0F		;lower nibble
	bra store_digit
get_high_nibble:
	bsr read_byte
	nsa			;swap high and low nibble
	and #$0F		;makes this mask work again
store_digit:
	jsr ascii_7seg		;convert BCD in A to segment mask in A
	sta ,X			;store into corresponding digit reg
	aix #1			;display ptr inc
	inc 1,sp		;nibble ptr inc
	cphx #{digit7 + 1}	;done all 8 digits?
	blo eight_loop
	pula
	rts
;
; Reads the byte from (active_buf + A) without corrupting display ptr in H:X.
;
read_byte:
	pshx
	ldx active_buf
	beq rb_in1
	add #input2
	tax
	lda ,X
	pulx
	rts
rb_in1: add #input1
	tax
	lda ,X
	pulx
	rts
	
	
	
	