################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../ff/can_log.c \
../ff/diskio.c \
../ff/ff.c \
../ff/ffsystem.c \
../ff/ffunicode.c \
../ff/sd_port.c \
../ff/sd_spi.c 

OBJS += \
./ff/can_log.o \
./ff/diskio.o \
./ff/ff.o \
./ff/ffsystem.o \
./ff/ffunicode.o \
./ff/sd_port.o \
./ff/sd_spi.o 

C_DEPS += \
./ff/can_log.d \
./ff/diskio.d \
./ff/ff.d \
./ff/ffsystem.d \
./ff/ffunicode.d \
./ff/sd_port.d \
./ff/sd_spi.d 


# Each subdirectory must supply rules for building sources it contributes
ff/%.o: ../ff/%.c
	@echo 'Building file: $<'
	@echo 'Invoking: Standard S32DS C Compiler'
	arm-none-eabi-gcc "@ff/can_log.args" -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


