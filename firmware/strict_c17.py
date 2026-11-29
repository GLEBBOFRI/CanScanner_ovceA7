Import("projenv")

# The SDK's RISC-V headers spell the compiler intrinsic "asm".
# Keep application sources in C17 mode and recognize that SDK spelling.
projenv.Append(CFLAGS=["-std=c17", "-Dasm=__asm__"])
