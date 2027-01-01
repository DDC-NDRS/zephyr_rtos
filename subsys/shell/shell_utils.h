/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef SHELL_UTILS_H__
#define SHELL_UTILS_H__

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SHELL_MSG_SPECIFY_SUBCOMMAND "Please specify a subcommand.\n"

/* Size of one hexdump line, including the terminating null character: the
 * offset, the bytes and the characters, each group of 8 separated by a space,
 * and the two '|'.
 */
#define Z_SHELL_HEXDUMP_LINE_SIZE                                                                  \
	(sizeof("00000000: ") + (4U * SHELL_HEXDUMP_BYTES_IN_LINE) +                               \
	 (2U * ((SHELL_HEXDUMP_BYTES_IN_LINE - 1U) / 8U)) + (sizeof("||") - 1U))

struct shell_alias {
    const char* alias;
    const char* command;
};

int32_t z_row_span_with_buffer_offsets_get(struct shell_multiline_cons* cons,
                                           uint16_t offset1,
                                           uint16_t offset2);

int32_t z_column_span_with_buffer_offsets_get(struct shell_multiline_cons* cons,
                                              uint16_t offset1,
                                              uint16_t offset2);

void z_shell_multiline_data_calc(struct shell_multiline_cons* cons,
                                 uint16_t buff_pos, uint16_t buff_len);

static inline size_t z_shell_strlen(char const* str) {
    return ((str == NULL) ? 0U : strlen(str));
}

char z_shell_make_argv(size_t* argc, char const** argv,
                       char* cmd, uint8_t max_argc);

/** @brief Removes pattern and following space
 *
 */
void z_shell_pattern_remove(char* buff, uint16_t* buff_len, char const* pattern);

/** @brief Get subcommand with given index from the root.
 *
 * @param parent    Parent entry. Null to get root command from index.
 * @param idx       Command index.
 * @param dloc  Location used to write dynamic entry.
 *
 * @return Fetched command or null if command with that index does not exist.
 */
struct shell_static_entry const* z_shell_cmd_get(struct shell_static_entry const* parent, 
                                                 size_t idx,
                                                 struct shell_static_entry* dloc);

struct shell_static_entry const* z_shell_find_cmd(struct shell_static_entry const* parent,
                                                  char const* cmd_str,
                                                  struct shell_static_entry* dloc);

/* @internal @brief Function returns pointer to a shell's subcommands array
 * for a level given by argc and matching command pattern provided in argv.
 *
 * @param sh        Entry. NULL for root entry.
 * @param argc      Number of arguments.
 * @param argv      Pointer to an array with arguments.
 * @param match_arg Subcommand level of last matching argument.
 * @param d_entry   Shell static command descriptor.
 * @param only_static   If true search only for static commands.
 *
 * @return      Pointer to found command.
 */
struct shell_static_entry const* z_shell_get_last_command(struct shell_static_entry const* entry,
                                                          size_t argc,
                                                          char const* argv[],
                                                          size_t* match_arg,
                                                          struct shell_static_entry* dloc,
                                                          bool only_static);

void z_shell_spaces_trim(char* str);
void z_shell_cmd_trim(struct shell const* sh);

struct shell_static_entry const* root_cmd_find(char const* syntax);

static inline void z_transport_buffer_flush(struct shell const* sh) {
    z_shell_fprintf_buffer_flush(sh->fprintf_ctx);
}

static inline bool z_shell_in_select_mode(struct shell const* sh) {
    return sh->ctx->selected_cmd == NULL ? false : true;
}

int z_shell_find_alias(char const* cmd_str, char const** output);
int z_shell_expand_alias(char* cmd_buf, size_t cmd_buf_size);

/**
 * @brief Format one line of hexdump output.
 *
 * The line has the format of shell_hexdump_line(), without a newline.
 *
 * @param[out] buf    Buffer of at least Z_SHELL_HEXDUMP_LINE_SIZE bytes.
 * @param[in]  size   Size of @p buf.
 * @param[in]  offset Offset to show for this line.
 * @param[in]  data   Data of this line.
 * @param[in]  len    Length of data, at most SHELL_HEXDUMP_BYTES_IN_LINE.
 */
void z_shell_hexdump_line_format(char *buf, size_t size, unsigned int offset, const uint8_t *data,
				 size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SHELL_UTILS_H__ */
