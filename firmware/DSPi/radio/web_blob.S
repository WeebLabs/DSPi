/*
 * web_blob.S: the web console's page, headphone list and welcome page, gzip files made by its npm run pack
 * ("Web console server" in current_architecture.md). Flash only.
 */
    .section .rodata.web_blob, "a"

    .balign 4
    .global web_page, web_page_end
web_page:
    .incbin "page.gz"
web_page_end:

    .balign 4
    .global web_list, web_list_end
web_list:
    .incbin "headphones.gz"
web_list_end:

    .balign 4
    .global web_hello, web_hello_end
web_hello:
    .incbin "welcome.gz"
web_hello_end:
