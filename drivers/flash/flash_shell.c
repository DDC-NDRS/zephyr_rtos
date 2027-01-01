/*
 * Copyright (c) 2017-2023 Nordic Semiconductor ASA
 * Copyright (c) 2018 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/minmax.h>

#ifdef CONFIG_FLASH_SHELL_TEST_COMMANDS
#include <zephyr/timing/timing.h>
#endif

#define SPEED_TEST_MAX_REPETITIONS 10000

/* Buffer is only needed for bytes that follow command and offset */
#define BUF_ARRAY_CNT (CONFIG_SHELL_ARGC_MAX - 3)

#define FLASH_LOAD_BUF_MAX 256

static const struct device *flash_load_dev;
static uint32_t flash_load_buf_size;
static uint32_t flash_load_addr;
static uint32_t flash_load_total;
static uint32_t flash_load_written;
static uint32_t flash_load_chunk;

static uint32_t flash_load_boff;
static uint8_t flash_load_buf[FLASH_LOAD_BUF_MAX];

/* This only issues compilation error when it would not be possible
 * to extract at least one byte from command line arguments, yet
 * it does not warrant successful writes if BUF_ARRAY_CNT
 * is smaller than flash write alignment.
 */
BUILD_ASSERT(BUF_ARRAY_CNT >= 1);

static const struct device* const zephyr_flash_controller =
    DEVICE_DT_GET_OR_NULL(DT_CHOSEN(zephyr_flash_controller));

static __nocache __aligned(4) uint8_t m_test_arr[CONFIG_FLASH_SHELL_BUFFER_SIZE];
static __nocache __aligned(4) uint8_t m_cmp_arr[CONFIG_FLASH_SHELL_BUFFER_SIZE];
static __nocache __aligned(4) uint8_t m_flash_buf[SHELL_HEXDUMP_BYTES_IN_LINE];
static __nocache __aligned(4) uint32_t m_check_arr[BUF_ARRAY_CNT];
static __nocache __aligned(4) uint32_t m_buf_arr[BUF_ARRAY_CNT];

static int parse_u32(const struct shell* sh, char const* str, int base,
                     char const* name, uint32_t* val) {
    unsigned long long tmp;
    int err = 0;

    tmp = shell_strtoull(str, base, &err);
    if ((err != 0) || (tmp > UINT32_MAX)) {
        shell_error(sh, "Invalid %s: %s", name, str);
        return (-EINVAL);
    }

    *val = (uint32_t)tmp;

    return (0);
}

static int parse_helper(const struct shell* sh, size_t* argc, char** argv[],
                        const struct device** flash_dev, uint32_t* addr) {
    bool addr_first;
    int err = 0;
    int ret;

    *addr = (uint32_t)shell_strtoul((*argv)[1], 16, &err);
    addr_first = (err == 0);

    if (!addr_first) {
        /* flash controller from user input */
        *flash_dev = shell_device_get_binding((*argv)[1]);
        if (!*flash_dev) {
            shell_error(sh, "Given flash device was not found");
            return (-ENODEV);
        }
    }
    else if (zephyr_flash_controller != NULL) {
        /* default to zephyr,flash-controller */
        if (!device_is_ready(zephyr_flash_controller) ||
            zephyr_flash_controller->api == NULL) {
            shell_error(sh, "Default flash driver not ready or unsupported");
            return (-ENODEV);
        }

        *flash_dev = zephyr_flash_controller;
    }
    else {
        /* no flash controller given, no default available */
        shell_error(sh, "No flash device specified (required)");
        return (-ENODEV);
    }

    if (addr_first) {
        return (0);
    }

    /* The shell's mandatory arg count already guarantees argc >= 3 for erase, write, load, test
     * and the *_test commands. This check only fires for read, page_info, is_bad and mark_bad
     * (mandatory 2, device name given without an address).
     */
    if (*argc < 3) {
        shell_error(sh, "Missing address.");
        return (-EINVAL);
    }

    ret = parse_u32(sh, (*argv)[2], 16, "address", addr);
    if (ret != 0) {
        return (ret);
    }

    (*argc)--;
    (*argv)++;

    return (0);
}

static int cmd_flash_shell_erase(const struct shell* sh, size_t argc, char* argv[]) {
    int result = -ENOTSUP;

    #if defined(CONFIG_FLASH_HAS_EXPLICIT_ERASE)
    const struct device* flash_dev;
    uint32_t page_addr;
    uint32_t size;
    int err = 0;

    /* No argc check needed: SHELL_CMD_ARG(erase, ..., 3, 1) makes the shell reject argc < 3
     * before this handler runs.
     */

    /* For safety, require explicit device name for erase operations */
    /* Check if first argument is a device name (not a number) */
    (void)shell_strtoul(argv[1], 16, &err);
    if (err == 0) {
        /* First argument is a number, not a device name */
        shell_error(sh, "Incorrect device name");
        shell_print(sh, "Usage: flash erase <device> <address> [size]");
        return (-EINVAL);
    }

    result = parse_helper(sh, &argc, &argv, &flash_dev, &page_addr);
    if (result != 0) {
        return (result);
    }

    if (argc > 2) {
        result = parse_u32(sh, argv[2], 0, "size", &size);
        if (result != 0) {
            return (result);
        }
    }
    else {
        struct flash_pages_info info;

        result = flash_get_page_info_by_offs(flash_dev, page_addr, &info);
        if (result != 0) {
            shell_error(sh, "Could not determine page size, "
                        "code %d.", result);
            return (-EINVAL);
        }

        size = info.size;
    }

    if (size == 0) {
        shell_error(sh, "Invalid size: 0");
        return -EINVAL;
    }

    result = flash_erase(flash_dev, page_addr, size);
    if (result != 0) {
        shell_error(sh, "Erase Failed, code %d.", result);
    }
    else {
        shell_print(sh, "Erase success.");
    }
    #endif

    return (result);
}

static int cmd_flash_shell_write(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    uint32_t w_addr;
    int ret;
    size_t op_size;
    int err = 0;

    /* No argc check needed: SHELL_CMD_ARG(write, ..., 4, BUF_ARRAY_CNT) makes the shell reject
     * argc < 4 before this handler runs.
     */

    /* For safety, require explicit device name for write operations */
    /* Check if first argument is a device name (not a number) */
    (void)shell_strtoul(argv[1], 16, &err);
    if (err == 0) {
        /* First argument is a number, not a device name */
        shell_error(sh, "Incorrect device name");
        shell_print(sh, "Usage: flash write <device> <address> <data>...");
        return (-EINVAL);
    }

    ret = parse_helper(sh, &argc, &argv, &flash_dev, &w_addr);
    if (ret != 0) {
        return (ret);
    }

    /* No "missing data" check needed: argc >= 4 on entry and parse_helper() consumes one (the
     * device is mandatory above), so at least one data word is always present.
     */

    op_size = 0;
    for (int i = 2; i < argc; i++) {
        int j = (i - 2);

        ret = parse_u32(sh, argv[i], 16, "data", &m_buf_arr[j]);
        if (ret != 0) {
            return (ret);
        }

        m_check_arr[j] = ~m_buf_arr[j];

        op_size += sizeof(m_buf_arr[0]);
    }

    if (flash_write(flash_dev, w_addr, m_buf_arr, op_size) != 0) {
        shell_error(sh, "Write internal ERROR!");
        return (-EIO);
    }

    shell_print(sh, "Write OK.");

    if (flash_read(flash_dev, w_addr, m_check_arr, op_size) < 0) {
        shell_print(sh, "Verification read ERROR!");
        return (-EIO);
    }

    if (memcmp(m_buf_arr, m_check_arr, op_size) == 0) {
        shell_print(sh, "Verified.");
    }
    else {
        shell_error(sh, "Verification ERROR!");
        return (-EIO);
    }

    return (0);
}

static int cmd_flash_shell_copy(const struct shell* sh, size_t argc, char* argv[]) {
    int ret;
    uint32_t size;
    uint32_t src_offset;
    uint32_t dst_offset;
    const struct device* src_dev;
    const struct device* dst_dev;

    /* No argc check needed: SHELL_CMD_ARG(copy, ..., 6, 0) makes the shell require exactly
     * argc == 6, so argv[5] below is always valid.
     */

    src_dev = shell_device_get_binding(argv[1]);
    dst_dev = shell_device_get_binding(argv[2]);
    /* size will be padded to write_size bytes */
    if ((parse_u32(sh, argv[3], 0, "source offset", &src_offset) != 0) ||
        (parse_u32(sh, argv[4], 0, "destination offset", &dst_offset) != 0) ||
        (parse_u32(sh, argv[5], 0, "size", &size) != 0)) {
        return (-EINVAL);
    }

    ret = flash_copy(src_dev, src_offset, dst_dev, dst_offset, size, flash_load_buf,
                     sizeof(flash_load_buf));
    if (ret < 0) {
        shell_error(sh, "%s failed: %d", "flash_copy()", ret);
        return (-EIO);
    }

    shell_print(sh, "Copied %u bytes from %s:%x to %s:%x", size, argv[1], src_offset, argv[2],
                dst_offset);

    return (0);
}

static int cmd_flash_shell_read(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    uint32_t addr;
    uint32_t todo;
    uint32_t upto;
    uint32_t cnt;
    int ret;

    ret = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (ret != 0) {
        return (ret);
    }

    if (argc > 2) {
        ret = parse_u32(sh, argv[2], 0, "count", &cnt);
        if (ret != 0) {
            return (ret);
        }
    }
    else {
        cnt = 1U;
    }

    for (upto = 0; upto < cnt; upto += todo) {
        todo = z_min((cnt - upto), (uint32_t)SHELL_HEXDUMP_BYTES_IN_LINE);
        ret = flash_read(flash_dev, addr, &m_flash_buf[0], todo);
        if (ret != 0) {
            shell_error(sh, "Read ERROR!");
            return (-EIO);
        }
        shell_hexdump_line(sh, addr, &m_flash_buf[0], todo);
        addr += todo;
    }

    shell_print(sh, "");

    return (0);
}

static int cmd_flash_shell_test(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    uint32_t repeat;
    int result;
    uint32_t addr;
    uint32_t size;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result != 0) {
        return (result);
    }

    if (argc < 4) {
        shell_error(sh, "Missing repeat count.");
        return (-EINVAL);
    }

    if ((parse_u32(sh, argv[2], 16, "size", &size) != 0) ||
        (parse_u32(sh, argv[3], 16, "repeat", &repeat) != 0)) {
        return (-EINVAL);
    }

    if (size > CONFIG_FLASH_SHELL_BUFFER_SIZE) {
        shell_error(sh, "<size> must be at most 0x%x.",
                    CONFIG_FLASH_SHELL_BUFFER_SIZE);
        return (-EINVAL);
    }

    if (repeat == 0) {
        repeat = 1;
    }

    for (uint32_t i = 0; i < size; i++) {
        m_test_arr[i] = (uint8_t)i;
    }

    result = 0;

    while (repeat--) {
        result = flash_erase(flash_dev, addr, size);
        if (result) {
            shell_error(sh, "Erase Failed, code %d.", result);
            break;
        }

        shell_print(sh, "Erase OK.");

        result = flash_write(flash_dev, addr, m_test_arr, size);
        if (result != 0) {
            shell_error(sh, "Write failed, code %d", result);
            break;
        }

        shell_print(sh, "Write OK.");

        result = flash_read(flash_dev, addr, m_cmp_arr, size);

        if (result < 0) {
            shell_print(sh, "Verification read failed, code: %d", result);
            break;
        }

        if (memcmp(m_test_arr, m_cmp_arr, size) != 0) {
            result = -EIO;
            shell_error(sh, "Verification ERROR!");
            break;
        }

        shell_print(sh, "Verified OK.");
    }

    if (result == 0) {
        shell_print(sh, "Erase-Write-Verify test done.");
    }

    return (result);
}

#ifdef CONFIG_FLASH_SHELL_TEST_COMMANDS
static const uint8_t speed_types[][4] = { "B", "KiB", "MiB", "GiB" };
static const uint32_t speed_divisor = 1024;

static int read_write_erase_validate(const struct shell* sh, size_t argc, char* argv[],
                                     uint32_t* size, uint32_t* repeat) {
    if (argc < 4) {
        shell_error(sh, "Missing parameters: <device> <offset> <size> <repeat>");
        return (-EINVAL);
    }

    if ((parse_u32(sh, argv[2], 0, "size", size) != 0) ||
        (parse_u32(sh, argv[3], 0, "repeat", repeat) != 0)) {
        return (-EINVAL);
    }

    if (*size == 0 || *size > CONFIG_FLASH_SHELL_BUFFER_SIZE) {
        shell_error(sh, "<size> must be between 0x1 and 0x%x.",
                CONFIG_FLASH_SHELL_BUFFER_SIZE);
        return (-EINVAL);
    }

    if (*repeat == 0 || *repeat > SPEED_TEST_MAX_REPETITIONS) {
        shell_error(sh, "<repeat> must be between 1 and %d.", SPEED_TEST_MAX_REPETITIONS);
        return (-EINVAL);
    }

    return (0);
}

static void speed_output(const struct shell* sh, uint64_t total_time, uint32_t loops, uint32_t size) {
    uint64_t time_per_loop = timing_cycles_to_ns_avg(total_time, loops);
    double throughput = size;
    uint8_t speed_index = 0;

    if (time_per_loop > 0) {
        throughput *= NSEC_PER_SEC;
        throughput /= time_per_loop;
    }

    while (throughput >= (double)speed_divisor && speed_index < ARRAY_SIZE(speed_types)) {
        throughput /= (double)speed_divisor;
        ++speed_index;
    }

    shell_print(sh, "Total: %llu ns, Per loop: %llu ns, Speed: ~%.1f%sps",
                timing_cycles_to_ns(total_time), time_per_loop, throughput,
                speed_types[speed_index]);
}

static int cmd_read_test(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    uint32_t repeat;
    int result;
    uint32_t addr;
    uint32_t size;
    timing_t start_time, stop_time;
    uint64_t loop_time;
    uint64_t total_time = 0;
    uint32_t loops = 0;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result) {
        return (result);
    }

    result = read_write_erase_validate(sh, argc, argv, &size, &repeat);
    if (result) {
        return (result);
    }

    timing_init();
    timing_start();

    while (repeat--) {
        start_time = timing_counter_get();
        result = flash_read(flash_dev, addr, m_test_arr, size);
        stop_time = timing_counter_get();
        loop_time = timing_cycles_get(&start_time, &stop_time);

        if (result) {
            shell_error(sh, "Read failed: %d", result);
            break;
        }

        ++loops;
        total_time += loop_time;
        shell_print(sh, "Loop #%u done in %llu ns.", loops, timing_cycles_to_ns(loop_time));
    }

    if (result == 0) {
        speed_output(sh, total_time, loops, size);
    }

    timing_stop();

    return (result);
}

static int cmd_write_test(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    uint32_t repeat;
    int result;
    uint32_t addr;
    uint32_t size;
    timing_t start_time, stop_time;
    uint64_t loop_time;
    uint64_t total_time = 0;
    uint32_t loops = 0;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result) {
        return (result);
    }

    result = read_write_erase_validate(sh, argc, argv, &size, &repeat);
    if (result) {
        return (result);
    }

    for (uint32_t i = 0; i < size; i++) {
        m_test_arr[i] = (uint8_t)i;
    }

    timing_init();
    timing_start();

    while (repeat--) {
        start_time = timing_counter_get();
        result = flash_write(flash_dev, addr, m_test_arr, size);
        stop_time = timing_counter_get();
        loop_time = timing_cycles_get(&start_time, &stop_time);

        if (result) {
            shell_error(sh, "Write failed: %d", result);
            break;
        }

        ++loops;
        total_time += loop_time;
        shell_print(sh, "Loop #%u done in %llu ns.", loops, timing_cycles_to_ns(loop_time));
    }

    if (result == 0) {
        speed_output(sh, total_time, loops, size);
    }

    timing_stop();

    return (result);
}

static int cmd_erase_test(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    uint32_t repeat;
    int result;
    uint32_t addr;
    uint32_t size;
    timing_t start_time, stop_time;
    uint64_t loop_time;
    uint64_t total_time = 0;
    uint32_t loops = 0;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result) {
        return (result);
    }

    result = read_write_erase_validate(sh, argc, argv, &size, &repeat);
    if (result) {
        return (result);
    }

    for (uint32_t i = 0; i < size; i++) {
        m_test_arr[i] = (uint8_t)i;
    }

    timing_init();
    timing_start();

    while (repeat--) {
        start_time = timing_counter_get();
        result = flash_erase(flash_dev, addr, size);
        stop_time = timing_counter_get();
        loop_time = timing_cycles_get(&start_time, &stop_time);

        if (result) {
            shell_error(sh, "Erase failed: %d", result);
            break;
        }

        ++loops;
        total_time += loop_time;
        shell_print(sh, "Loop #%u done in %llu ns.", loops, timing_cycles_to_ns(loop_time));
    }

    if (result == 0) {
        speed_output(sh, total_time, loops, size);
    }

    timing_stop();

    return (result);
}

static int cmd_erase_write_test(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    uint32_t repeat;
    int result_erase;
    int result_write = 0;
    uint32_t addr;
    uint32_t size;
    timing_t start_time, stop_time;
    uint64_t loop_time;
    uint64_t total_time = 0;
    uint32_t loops = 0;

    result_erase = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result_erase) {
        return result_erase;
    }

    result_erase = read_write_erase_validate(sh, argc, argv, &size, &repeat);
    if (result_erase) {
        return result_erase;
    }

    for (uint32_t i = 0; i < size; i++) {
        m_test_arr[i] = (uint8_t)i;
    }

    timing_init();
    timing_start();

    while (repeat--) {
        start_time = timing_counter_get();
        result_erase = flash_erase(flash_dev, addr, size);
        result_write = flash_write(flash_dev, addr, m_test_arr, size);
        stop_time = timing_counter_get();
        loop_time = timing_cycles_get(&start_time, &stop_time);

        if (result_erase) {
            shell_error(sh, "Erase failed: %d", result_erase);
            break;
        }

        if (result_write != 0) {
            shell_error(sh, "Write failed: %d", result_write);
            break;
        }

        ++loops;
        total_time += loop_time;
        shell_print(sh, "Loop #%u done in %llu ns.", loops, timing_cycles_to_ns(loop_time));
    }

    if (result_erase == 0 && result_write == 0) {
        speed_output(sh, total_time, loops, size);
    }

    timing_stop();

    return (result_erase != 0 ? result_erase : result_write);
}
#endif

static int set_bypass(const struct shell* sh, shell_bypass_cb_t bypass) {
    static bool in_use;

    if (bypass && in_use) {
        shell_error(sh, "flash load supports setting bypass on a single instance.");

        return (-EBUSY);
    }

    /* Mark that we have set or unset the bypass function */
    in_use = bypass != NULL;

    if (in_use) {
        shell_print(sh, "Loading...");
    }

    shell_set_bypass(sh, bypass, NULL);

    return (0);
}

static void bypass_cb(struct shell const* sh, uint8_t* recv, size_t len, void* user_data) {
    uint32_t left_to_read = flash_load_total - flash_load_written - flash_load_boff;
    uint32_t to_copy = z_min(len, left_to_read);
    uint32_t copied = 0;

    ARG_UNUSED(user_data);

    while (copied < to_copy) {
        uint32_t buf_copy = z_min(to_copy, flash_load_buf_size - flash_load_boff);

        memcpy(flash_load_buf + flash_load_boff, recv + copied, buf_copy);

        flash_load_boff += buf_copy;
        copied += buf_copy;

        /* Buffer is full. Write data to memory. */
        if (flash_load_boff == flash_load_buf_size) {
            uint32_t addr = flash_load_addr + flash_load_written;
            int rc = flash_write(flash_load_dev, addr, flash_load_buf,
                                 flash_load_buf_size);

            if (rc != 0) {
                shell_error(sh, "Write to addr %x on dev %p ERROR!",
                            addr, flash_load_dev);
            }

            shell_print(sh, "Written chunk %d", flash_load_chunk);

            flash_load_written += flash_load_buf_size;
            flash_load_chunk++;
            flash_load_boff = 0;
        }
    }

    /* When data is not aligned to flash_load_buf_size there may be partial write
     * at the end.
     */
    if (flash_load_written < flash_load_total &&
        flash_load_written + flash_load_boff >= flash_load_total) {

        uint32_t addr = flash_load_addr + flash_load_written;
        int rc = flash_write(flash_load_dev, addr, flash_load_buf, flash_load_boff);

        if (rc != 0) {
            set_bypass(sh, NULL);
            shell_error(sh, "Write to addr %x on dev %p ERROR!",
                        addr, flash_load_dev);
            return;
        }

        shell_print(sh, "Written chunk %d", flash_load_chunk);
        flash_load_written += flash_load_boff;
        flash_load_chunk++;
    }

    if (flash_load_written >= flash_load_total) {
        set_bypass(sh, NULL);
        shell_print(sh, "Read all");
    }
}

static int cmd_flash_shell_load(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    int result;
    uint32_t addr;
    uint32_t size;
    ssize_t write_block_size;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result) {
        return (result);
    }

    if (argc < 3) {
        shell_error(sh, "Missing size.");
        return (-EINVAL);
    }

    result = parse_u32(sh, argv[2], 0, "size", &size);
    if (result != 0) {
        return (result);
    }

    write_block_size = flash_get_write_block_size(flash_dev);

    /* Check if size is aligned */
    if (size % write_block_size != 0) {
        shell_error(sh, "Size must be %zu bytes aligned", write_block_size);
        return (-EIO);
    }

    /* Align buffer size to write_block_size */
    flash_load_buf_size = FLASH_LOAD_BUF_MAX;

    if (flash_load_buf_size < write_block_size) {
        shell_error(sh, "Size of buffer is too small to be aligned to %zu.",
                    write_block_size);
        return (-ENOSPC);
    }

    /* If buffer size is not aligned then change its size. */
    if (flash_load_buf_size % write_block_size != 0) {
        flash_load_buf_size -= flash_load_buf_size % write_block_size;

        shell_warn(sh, "Load buffer was not aligned to %zu.", write_block_size);
        shell_warn(sh, "Effective load buffer size was set from %d to %d",
                   FLASH_LOAD_BUF_MAX, flash_load_buf_size);
    }

    /* Prepare data for callback. */
    flash_load_dev     = flash_dev;
    flash_load_addr    = addr;
    flash_load_total   = size;
    flash_load_written = 0;
    flash_load_boff    = 0;
    flash_load_chunk   = 0;

    shell_print(sh, "Send %d bytes to complete flash load command", size);

    set_bypass(sh, bypass_cb);

    return (0);
}

static int cmd_flash_shell_page_info(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    struct flash_pages_info info;
    int result;
    uint32_t addr;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result) {
        return (result);
    }

    result = flash_get_page_info_by_offs(flash_dev, addr, &info);

    if (result != 0) {
        shell_error(sh, "Could not determine page size, error code %d.", result);
        return (-EINVAL);
    }

    shell_print(sh, "Page for address 0x%x:\nstart offset: 0x%lx\nsize: %zu\nindex: %d", addr,
                (long)info.start_offset, info.size, info.index);

    return (0);
}

#if DT_HAS_COMPAT_STATUS_OKAY(fixed_partitions)
#define PRINT_PARTITION_INFO(part)                              \
    shell_print(sh, "%-32s %-15s 0x%08x %d KiB", DT_NODE_FULL_NAME(part), \
                DT_PROP_OR(part, label, ""), DT_REG_ADDR(part), DT_REG_SIZE(part) / 1024);

#define PRINT_ALL_PARTITIONS(parts) DT_FOREACH_CHILD(parts, PRINT_PARTITION_INFO);

static int cmd_partitions(const struct shell* sh, size_t argc, char* argv[]) {
    DT_FOREACH_STATUS_OKAY(fixed_partitions, PRINT_ALL_PARTITIONS);

    return (0);
}
#endif

#ifdef CONFIG_FLASH_EX_OP_ENABLED
static int cmd_flash_shell_is_bad(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    int result;
    uint32_t addr;
    int status = FLASH_BLOCK_BAD;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result) {
        return (result);
    }

    result = flash_ex_op(flash_dev, FLASH_EX_OP_IS_BAD_BLOCK, (uintptr_t)&addr, &status);
    if (result == -ENOTSUP) {
        shell_error(sh, "Device does not support checking for bad blocks");
    }
    else if (result != 0) {
        shell_error(sh, "Error checking for bad block, code %d", result);
    }
    else {
        if (status == FLASH_BLOCK_BAD) {
            shell_print(sh, "Bad block at 0x%x", addr);
        }
        else {
            shell_print(sh, "Good block at 0x%x", addr);
        }
    }

    return (result);
}

static int cmd_flash_shell_mark_bad(const struct shell* sh, size_t argc, char* argv[]) {
    const struct device* flash_dev;
    int result;
    uint32_t addr;

    result = parse_helper(sh, &argc, &argv, &flash_dev, &addr);
    if (result) {
        return (result);
    }

    result = flash_ex_op(flash_dev, FLASH_EX_OP_MARK_BAD_BLOCK, (uintptr_t)&addr, NULL);
    if (result == -ENOTSUP) {
        shell_error(sh, "Device does not support marking bad blocks");
    }
    else if (result != 0) {
        shell_error(sh, "Error marking bad block, code %d", result);
    }
    else {
        shell_print(sh, "Block at 0x%x marked as bad", addr);
    }

    return (result);
}
#endif /* CONFIG_FLASH_EX_OP_ENABLED */

static void device_name_get(size_t idx, struct shell_static_entry* entry);

SHELL_DYNAMIC_CMD_CREATE(dsub_device_name, device_name_get);

STRUCT_SECTION_START_EXTERN(Z_DEVICE_API_TYPE(flash));
extern const uint8_t Z_DEVICE_API_EXT_END(Z_DEVICE_API_TYPE(flash))[];

static bool device_is_flash(const struct device* dev) {
    return DEVICE_API_IS(flash, dev);
}

static void device_name_get(size_t idx, struct shell_static_entry* entry) {
    const struct device* dev = shell_device_filter(idx, device_is_flash);

    entry->syntax  = (dev != NULL) ? dev->name : NULL;
    entry->handler = NULL;
    entry->help    = NULL;
    entry->subcmd  = &dsub_device_name;
}

#define HELP_COPY                                               \
    SHELL_HELP("Copy data from one flash device to another",    \
               "<src_device> <dst_device> <src_offset> <dst_offset> <size>")
#define HELP_ERASE SHELL_HELP("Erase pages on a flash device", "<device> <page address> [<size>]")
#define HELP_READ  /**/                                         \
    SHELL_HELP("Read data from a flash device", "[<device>] <address> [<byte count>]")
#define HELP_TEST SHELL_HELP("Test flash device", "[<device>] <address> <size> <repeat count>")
#define HELP_WRITE                                              \
    SHELL_HELP("Write data to a flash device", "<device> <address> <dword> [<dword>...]")
#define HELP_LOAD      SHELL_HELP("Load data into a flash device", "[<device>] <address> <size>")
#define HELP_PAGE_INFO SHELL_HELP("Get information about a flash page", "[<device>] <address>")

SHELL_STATIC_SUBCMD_SET_CREATE(
    flash_cmds, /**/
    SHELL_CMD_ARG(copy, &dsub_device_name,
                  HELP_COPY,
                  cmd_flash_shell_copy, 6, 0),
    SHELL_CMD_ARG(erase, &dsub_device_name,
                  HELP_ERASE,
                  cmd_flash_shell_erase, 3, 1),
    SHELL_CMD_ARG(read, &dsub_device_name,
                  HELP_READ,
                  cmd_flash_shell_read, 2, 2),
    SHELL_CMD_ARG(test, &dsub_device_name,
                  HELP_TEST,
                  cmd_flash_shell_test, 4, 1),
    SHELL_CMD_ARG(write, &dsub_device_name,
                  HELP_WRITE,
                  cmd_flash_shell_write, 4, BUF_ARRAY_CNT),
    SHELL_CMD_ARG(load, &dsub_device_name,
                  HELP_LOAD,
                  cmd_flash_shell_load, 3, 1),
    SHELL_CMD_ARG(page_info, &dsub_device_name,
                  HELP_PAGE_INFO,
                  cmd_flash_shell_page_info, 2, 1),

    #if DT_HAS_COMPAT_STATUS_OKAY(fixed_partitions)
    #define HELP_PARTITIONS SHELL_HELP("Get partitionsformation", "")
    SHELL_CMD_ARG(partitions, &dsub_device_name,
                  HELP_PARTITIONS,
                  cmd_partitions, 1, 0),
    #endif

    #ifdef CONFIG_FLASH_EX_OP_ENABLED
    #define HELP_IS_BAD SHELL_HELP("Check if a block is bad", "[<device>] <address>")
    #define HELP_MARK_BAD SHELL_HELP("Mark a block as bad", "[<device>] <address>")

    SHELL_CMD_ARG(is_bad, &dsub_device_name, HELP_IS_BAD, cmd_flash_shell_is_bad, 2, 1),
    SHELL_CMD_ARG(mark_bad, &dsub_device_name, HELP_MARK_BAD, cmd_flash_shell_mark_bad, 2, 1),
    #endif /* CONFIG_FLASH_EX_OP_ENABLED */

    #ifdef CONFIG_FLASH_SHELL_TEST_COMMANDS
    #define HELP_READ_TEST                                      \
    SHELL_HELP("Read test on a flash device", "[<device>] <address> <size> <repeat count>")
    #define HELP_WRITE_TEST                                     \
    SHELL_HELP("Write test on a flash device", "[<device>] <address> <size> <repeat count>")
    #define HELP_ERASE_TEST                                     \
    SHELL_HELP("Erase test on a flash device", "[<device>] <address> <size> <repeat count>")
    #define HELP_ERASE_WRITE_TEST                               \
    SHELL_HELP("Erase and write test on a flash device",        \
               "[<device>] <address> <size> <repeat count>")

    SHELL_CMD_ARG(read_test, &dsub_device_name,
                  HELP_READ_TEST,
                  cmd_read_test, 4, 1),
    SHELL_CMD_ARG(write_test, &dsub_device_name,
                  HELP_WRITE_TEST,
                  cmd_write_test, 4, 1),
    SHELL_CMD_ARG(erase_test, &dsub_device_name,
                  HELP_ERASE_TEST,
                  cmd_erase_test, 4, 1),
    SHELL_CMD_ARG(erase_write_test, &dsub_device_name,
                  HELP_ERASE_WRITE_TEST,
                  cmd_erase_write_test, 4, 1),
    #endif

    SHELL_SUBCMD_SET_END
);

static int cmd_flash(const struct shell* sh, size_t argc, char** argv) {
    shell_error(sh, "%s:unknown parameter: %s", argv[0], argv[1]);

    return (-EINVAL);
}

SHELL_CMD_ARG_REGISTER(flash, &flash_cmds, "Flash shell commands",
                       cmd_flash, 2, 0);
