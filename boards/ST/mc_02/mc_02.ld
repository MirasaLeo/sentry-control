.dma_data (NOLOAD) : ALIGN(32)
{
    __dma_data_start = .;
    KEEP(*(.dma_data))
    KEEP(*(.dma_data.*))
    __dma_data_end = .;
} > DMA_BUFFER
