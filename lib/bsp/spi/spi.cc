#include "spi.hpp"
#include "bsp/dma/dma.hpp"
#include "syscalls/kernel.h"
#include "utility/user_assert.hpp"
#include "zephyr/device.h"
#include "zephyr/drivers/spi.h"
#include <cstddef>
namespace bsp::spi {
SpiDevice::SpiDevice(struct spi_config config)
    : cfg_(config)
{
}

Spi::Spi(const struct device* dev)
    : dev_(dev)

{
    assert_always(device_is_ready(dev_) && "SPI device not ready");
    tx_buffer_ = bsp::dma::DMAManager::getInstance().allocate(max_transfer_size_);
    rx_buffer_ = bsp::dma::DMAManager::getInstance().allocate(max_transfer_size_);

    assert_always(tx_buffer_ != nullptr && "Failed to allocate SPI TX buffer");
    assert_always(rx_buffer_ != nullptr && "Failed to allocate SPI RX buffer");

    k_poll_signal_init(&sig);
    k_poll_signal_raise(&sig, 0);
}

void Spi::transmit_receive_callback(const struct device* dev, int result, void* data)
{
    if (data == nullptr)
        return;

    auto spi = reinterpret_cast<Spi*>(data);

    std::size_t rx_size = 0;
    for (std::size_t i = 0; i < spi->bufs_array_size_; ++i) {
        rx_size += spi->rx_size_sort_[i];
    }
    spi->current_device_->transmit_receive_callback(spi->rx_buffer_, rx_size);

    k_poll_signal_raise(&spi->sig, result);
}

Spi::cTransmitReceiveTask::cTransmitReceiveTask(Spi* spi)
    : tx_buffer(spi->tx_buffer_)
    , spi_(spi)
{
}

Spi::cTransmitReceiveTask::cTransmitReceiveTask(cTransmitReceiveTask&& task)
    : tx_buffer(task.tx_buffer)
    , spi_(task.spi_)
{
    task.spi_ = nullptr;
}

Spi::cTransmitReceiveTask::~cTransmitReceiveTask()
{
    {
        if (spi_ != nullptr) {
            for (size_t i = 0; i < spi_->bufs_array_size_; ++i) {
                spi_->tx_bufs_[i].buf = i == 0 ? spi_->tx_buffer_ : reinterpret_cast<std::byte*>(spi_->tx_bufs_[i - 1].buf) + spi_->tx_size_sort_[i - 1];
                spi_->tx_bufs_[i].len = spi_->tx_size_sort_[i];

                if (spi_->rx_size_sort_[i] == 0) {
                    spi_->rx_bufs_[i].buf = nullptr;
                } else {
                    spi_->rx_bufs_[i].buf = i == 0 ? spi_->rx_buffer_ : reinterpret_cast<std::byte*>(spi_->rx_bufs_[i - 1].buf) + spi_->rx_size_sort_[i - 1];
                }
                spi_->rx_bufs_[i].len = spi_->rx_size_sort_[i];
            }
            struct spi_buf_set tx_buf_set = {
                .buffers = spi_->tx_bufs_,
                .count = spi_->bufs_array_size_,
            };
            struct spi_buf_set rx_buf_set = {
                .buffers = spi_->rx_bufs_,
                .count = spi_->bufs_array_size_,
            };

            spi_transceive_cb(spi_->dev_, &spi_->current_device_->cfg_, &tx_buf_set, &rx_buf_set, Spi::transmit_receive_callback, reinterpret_cast<void*>(spi_));
            spi_->task_created_ = false;
        }
    }
}
}