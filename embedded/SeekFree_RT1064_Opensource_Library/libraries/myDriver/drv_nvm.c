#include "drv_nvm.h"

#include <stddef.h>
#include "zf_driver_flash.h"

static uint8_t drv_nvm_initialized;

static uint8_t drv_nvm_init(void)
{
    if (drv_nvm_initialized == 0U)
    {
        if (flash_init() != 0U)
        {
            return 0U;
        }
        drv_nvm_initialized = 1U;
    }
    return 1U;
}

static uint8_t drv_nvm_arguments_valid(uint32_t page_index,
                                       const uint32_t *words,
                                       uint16_t word_count)
{
    return ((words != NULL) &&
            (page_index < DRV_NVM_PAGE_COUNT) &&
            (word_count > 0U) &&
            (word_count <= DRV_NVM_WORD_COUNT_PER_PAGE)) ? 1U : 0U;
}

uint8_t drv_nvm_read_words(uint32_t page_index, uint32_t *words,
                           uint16_t word_count)
{
    uint32_t sector;
    flash_page_enum page;

    if ((drv_nvm_arguments_valid(page_index, words, word_count) == 0U) ||
        (drv_nvm_init() == 0U))
    {
        return 0U;
    }
    sector = page_index / FLASH_PAGE_NUM;
    page = (flash_page_enum)(page_index % FLASH_PAGE_NUM);
    flash_read_page(sector, page, words, word_count);
    return 1U;
}

uint8_t drv_nvm_write_words(uint32_t page_index, const uint32_t *words,
                            uint16_t word_count)
{
    uint32_t sector;
    flash_page_enum page;

    if ((drv_nvm_arguments_valid(page_index, words, word_count) == 0U) ||
        (drv_nvm_init() == 0U))
    {
        return 0U;
    }
    sector = page_index / FLASH_PAGE_NUM;
    page = (flash_page_enum)(page_index % FLASH_PAGE_NUM);
    if (flash_erase_page(sector, page) != 0U)
    {
        return 0U;
    }
    if (flash_write_page(sector, page, words, word_count) != 0U)
    {
        return 0U;
    }
    return 1U;
}
