################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../generate/include/Lpspi_Ip_Sa_PBcfg.c 

OBJS += \
./generate/include/Lpspi_Ip_Sa_PBcfg.o 

C_DEPS += \
./generate/include/Lpspi_Ip_Sa_PBcfg.d 


# Each subdirectory must supply rules for building sources it contributes
generate/include/%.o: ../generate/include/%.c
	@echo 'Building file: $<'
	@echo 'Invoking: Standard S32DS C Compiler'
	arm-none-eabi-gcc "@generate/include/Lpspi_Ip_Sa_PBcfg.args" -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


