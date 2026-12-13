# Tells CMake to look for arm-none-eabi-gcc, 
# Tells it not to panic because there is no Windows "executable" being made, 
# Sets the critical hardware flags ($mcpu=cortex-m4$, $mthumb$, and hardware floating point support) required for the STM32F469 processor.


# Target Operating System (Generic for bare-metal embedded)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Force CMake to use the arm-none-eabi cross compilers
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)

# Skip compiler checks that look for standard OS executables
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Compiler flags for the STM32F469 (Cortex-M4 with Hardware Floating Point)
set(MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")

set(CMAKE_C_FLAGS "${MCU_FLAGS} -Wall -Wextra")
set(CMAKE_CXX_FLAGS "${MCU_FLAGS} -Wall -Wextra")
set(CMAKE_ASM_FLAGS "${MCU_FLAGS}")