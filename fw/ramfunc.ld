/* the trailing align reads the size of the previous linker pass, which never shrinks: size the payload here */
__ramfunc_size = . - __ramfunc_start;
