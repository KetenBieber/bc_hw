# STM32F103 ES096 §2.8.1. Arm RX DMA while ADDR still stretches SCL.
# Stop on HAL changes instead of silently losing the workaround on regeneration.
function(configure_i2c_dma)
    get_target_property(sources STM32_Drivers SOURCES)
    set(driver "${sources}")
    list(FILTER driver INCLUDE REGEX "/stm32f1xx_hal_i2c[.]c$")
    list(LENGTH driver count)
    if(NOT count EQUAL 1)
        message(FATAL_ERROR "Expected one STM32F1 I2C HAL source")
    endif()
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${driver}")
    file(READ "${driver}" hal)
    set(original [=[        /* Clear ADDR flag */
        __HAL_I2C_CLEAR_ADDRFLAG(hi2c);

        /* Process Unlocked */
        __HAL_UNLOCK(hi2c);

        /* Note : The I2C interrupts must be enabled after unlocking current process
        to avoid the risk of I2C interrupt handle execution before current
        process unlock */
        /* Enable ERR interrupt */
        __HAL_I2C_ENABLE_IT(hi2c, I2C_IT_ERR);

        /* Enable DMA Request */
        hi2c->Instance->CR2 |= I2C_CR2_DMAEN;]=])
    string(FIND "${hal}" "HAL_StatusTypeDef HAL_I2C_Mem_Read_DMA(" begin)
    string(FIND "${hal}" "HAL_StatusTypeDef HAL_I2C_IsDeviceReady(" end)
    if(begin LESS 0 OR end LESS_EQUAL begin)
        message(FATAL_ERROR "Review STM32F1 HAL memory read boundaries")
    endif()
    math(EXPR length "${end} - ${begin}")
    string(SUBSTRING "${hal}" ${begin} ${length} read_dma)
    string(FIND "${read_dma}" "${original}" first)
    string(FIND "${read_dma}" "${original}" last REVERSE)
    if(first LESS 0 OR NOT first EQUAL last)
        message(FATAL_ERROR "Review ADDR/DMAEN ordering in HAL_I2C_Mem_Read_DMA")
    endif()
    set(replacement [=[        /* No polling under PRIMASK. Unlock before enabling IRQ sources. */
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        __HAL_UNLOCK(hi2c);
        hi2c->Instance->CR2 |= I2C_IT_ERR | I2C_CR2_DMAEN;
        __HAL_I2C_CLEAR_ADDRFLAG(hi2c);
        __set_PRIMASK(mask);]=])
    string(REPLACE "${original}" "${replacement}" fixed "${read_dma}")
    string(REPLACE "${read_dma}" "${fixed}" hal "${hal}")
    set(output "${CMAKE_CURRENT_BINARY_DIR}/stm32f1xx_hal_i2c.c")
    file(CONFIGURE OUTPUT "${output}" CONTENT "${hal}" @ONLY)
    list(REMOVE_ITEM sources "${driver}")
    set_property(TARGET STM32_Drivers PROPERTY SOURCES ${sources} "${output}")
endfunction()
configure_i2c_dma()
