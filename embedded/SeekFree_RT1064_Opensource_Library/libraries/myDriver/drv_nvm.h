#ifndef DRV_NVM_H
#define DRV_NVM_H

#include <stdint.h>

#define DRV_NVM_PAGE_SIZE_BYTES      4096U
#define DRV_NVM_WORD_COUNT_PER_PAGE  (DRV_NVM_PAGE_SIZE_BYTES / 4U)
#define DRV_NVM_PAGE_COUNT           1024U

/* 外部 Flash 页访问。page_index 为 0~1023；写入会先擦除整页。
 * 调用者负责串行化访问，不得在中断中调用。成功返回 1。 */
uint8_t drv_nvm_read_words(uint32_t page_index, uint32_t *words,
                           uint16_t word_count);
uint8_t drv_nvm_write_words(uint32_t page_index, const uint32_t *words,
                            uint16_t word_count);

#endif
