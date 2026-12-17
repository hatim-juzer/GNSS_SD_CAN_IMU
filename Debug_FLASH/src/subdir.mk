################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../src/asm330.c \
../src/can_tlm.c \
../src/imu_app.c \
../src/imu_calib.c \
../src/imu_math.c \
../src/imu_port_s32k312.c \
../src/kalman.c \
../src/main.c \
../src/sd_diskio.c 

OBJS += \
./src/asm330.o \
./src/can_tlm.o \
./src/imu_app.o \
./src/imu_calib.o \
./src/imu_math.o \
./src/imu_port_s32k312.o \
./src/kalman.o \
./src/main.o \
./src/sd_diskio.o 

C_DEPS += \
./src/asm330.d \
./src/can_tlm.d \
./src/imu_app.d \
./src/imu_calib.d \
./src/imu_math.d \
./src/imu_port_s32k312.d \
./src/kalman.d \
./src/main.d \
./src/sd_diskio.d 


# Each subdirectory must supply rules for building sources it contributes
src/%.o: ../src/%.c
	@echo 'Building file: $<'
	@echo 'Invoking: Standard S32DS C Compiler'
	arm-none-eabi-gcc "@src/asm330.args" -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


