	.section .rodata
	.balign 4
	.global about_text_start
about_text_start:
	.incbin "ABOUT.txt"
	.global about_text_end
about_text_end:
	.byte 0
	.balign 4
