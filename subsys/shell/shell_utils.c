/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <ctype.h>
#include <zephyr/device.h>
#include <zephyr/sys/iterable_sections.h>
#include <zephyr/shell/shell_remote.h>
#include <stdlib.h>
#include "shell_utils.h"
#include "shell_wildcard.h"

TYPE_SECTION_START_EXTERN(union shell_cmd_entry, shell_dynamic_subcmds);
TYPE_SECTION_END_EXTERN(union shell_cmd_entry, shell_dynamic_subcmds);

TYPE_SECTION_START_EXTERN(union shell_cmd_entry, shell_subcmds);
TYPE_SECTION_END_EXTERN(union shell_cmd_entry, shell_subcmds);

#if defined(CONFIG_SHELL_ALIASES)
extern const struct shell_alias shell_aliases[];
#endif

/* Macro creates empty entry at the bottom of the memory section with subcommands
 * it is used to detect end of subcommand set that is located before this marker.
 */
#define Z_SHELL_SUBCMD_END_MARKER_CREATE()                          \
    MSC_DECLARE_SECTION("._shell_subcmds.static")                   \
    static const TYPE_SECTION_ITERABLE(struct shell_static_entry,   \
                                       z_shell_subcmd_end_marker, shell_subcmds, Z_SHELL_UNDERSCORE(999))

Z_SHELL_SUBCMD_END_MARKER_CREATE();

static inline const union shell_cmd_entry* shell_root_cmd_get(uint32_t id) {
    const union shell_cmd_entry* cmd;

    TYPE_SECTION_GET(union shell_cmd_entry, shell_root_cmds, id, &cmd);

    return (cmd);
}

/* Determine if entry is a dynamic command by checking if address is within
 * dynamic commands memory section.
 */
static inline bool is_dynamic_cmd(const union shell_cmd_entry* entry) {
    return ((entry >= TYPE_SECTION_START(shell_dynamic_subcmds)) &&
            (entry < TYPE_SECTION_END(shell_dynamic_subcmds)));
}

/* Determine if entry is a section command by checking if address is within
 * subcommands memory section.
 */
static inline bool is_section_cmd(const union shell_cmd_entry* entry) {
    return ((entry >= TYPE_SECTION_START(shell_subcmds)) &&
            (entry < TYPE_SECTION_END(shell_subcmds)));
}

/* Calculates relative line number of given position in buffer */
static uint32_t line_num_with_buffer_offset_get(struct shell_multiline_cons* cons,
                                                uint16_t buffer_pos) {
    return ((buffer_pos + cons->name_len) / cons->terminal_wid);
}

/* Calculates column number of given position in buffer */
static uint32_t col_num_with_buffer_offset_get(struct shell_multiline_cons* cons,
                                               uint16_t buffer_pos) {
    /* columns are counted from 1 */
    return (1 + ((buffer_pos + cons->name_len) % cons->terminal_wid));
}

int32_t z_column_span_with_buffer_offsets_get(struct shell_multiline_cons* cons,
                                              uint16_t offset1,
                                              uint16_t offset2) {
    return (col_num_with_buffer_offset_get(cons, offset2) -
            col_num_with_buffer_offset_get(cons, offset1));
}

int32_t z_row_span_with_buffer_offsets_get(struct shell_multiline_cons* cons,
                                           uint16_t offset1,
                                           uint16_t offset2) {
    return (line_num_with_buffer_offset_get(cons, offset2) -
            line_num_with_buffer_offset_get(cons, offset1));
}

void z_shell_multiline_data_calc(struct shell_multiline_cons* cons,
                                 uint16_t buff_pos, uint16_t buff_len) {
    /* Current cursor position in command.
     * +1 -> because home position is (1, 1)
     */
    cons->cur_x = (buff_pos + cons->name_len) % cons->terminal_wid + 1;
    cons->cur_y = (buff_pos + cons->name_len) / cons->terminal_wid + 1;

    /* Extreme position when cursor is at the end of command. */
    cons->cur_y_end = (buff_len + cons->name_len) / cons->terminal_wid + 1;
    cons->cur_x_end = (buff_len + cons->name_len) % cons->terminal_wid + 1;
}

/* Unescapes one argument in place using independent read (src) and write
 * (dst) cursors, so every input byte is inspected once and each output byte
 * is written at most once. This avoids the memmove()+z_shell_strlen() pair
 * the previous implementation called on every removed quote/escape char,
 * which rescanned the *entire remaining buffer* (including still-unparsed
 * arguments) each time and made parsing O(n^2) on inputs with many escapes.
 * dst never runs ahead of src, so writes always stay within the bounds of
 * the original NUL-terminated string. Bytes skipped between dst and src
 * (removed quotes/escapes) are simply abandoned in the buffer; that's safe
 * because each argv string is independent and does not need to stay packed
 * contiguously with the arguments that follow it.
 */
static char make_argv(char** ppcmd) {
    char* src = *ppcmd;
    char* dst = src;
    char quote = 0;
    char c;

    while (true) {
        c = *src;

        if (c == '\0') {
            break;
        }

        if (!quote) {
            switch (c) {
                case '\\' : {
                    char t = *(src + 1);

                    if (t != '\0') {
                        *dst++ = t;
                        src += 2;
                    }
                    else {
                        /* trailing lone backslash: drop it, stop at EOS */
                        src += 1;
                    }
                    continue;
                }

                case '\'' :
                case '\"' :
                    quote = c;
                    src += 1;
                    continue;

                default :
                    break;
            }
        }

        if (quote == c) {
            quote = 0;
            src += 1;
            continue;
        }

        if (quote && c == '\\') {
            char t = *(src + 1);

            if (t == quote) {
                *dst++ = t;
                src += 2;
                continue;
            }

            if (t == '0') {
                uint_fast8_t i;
                uint_fast8_t v = 0U;

                for (i = 2U; i < (2U + 3U); i++) {
                    t = *(src + i);

                    if ((t >= '0') && (t <= '7')) {
                        v = (uint_fast8_t)((v << 3) | (t - '0'));
                    }
                    else {
                        break;
                    }
                }

                if (i > 2) {
                    *dst++ = (char)v;
                    src += i;
                    continue;
                }
            }

            if (t == 'x') {
                uint_fast8_t i;
                uint_fast8_t v = 0U;

                for (i = 2U; i < (2U + 2U); i++) {
                    t = *(src + i);

                    if ((t >= '0') && (t <= '9')) {
                        v = (uint_fast8_t)((v << 4) | (t - '0'));
                    }
                    else if ((t >= 'a') && (t <= 'f')) {
                        v = (uint_fast8_t)((v << 4) | (t - 'a' + 10));
                    }
                    else if ((t >= 'A') && (t <= 'F')) {
                        v = (uint_fast8_t)((v << 4) | (t - 'A' + 10));
                    }
                    else {
                        break;
                    }
                }

                if (i > 2U) {
                    *dst++ = (char)v;
                    src += i;
                    continue;
                }
            }
        }

        if (!quote && isspace((int)c) != 0) {
            break;
        }

        *dst++ = *src++;
    }

    if (dst != src) {
        /* Only terminate here if compaction actually shortened the token
         * (quotes/escapes were removed). Otherwise dst == src and that byte
         * is the real delimiter (space or NUL) that the caller still needs
         * to see untouched.
         */
        *dst = '\0';
    }
    *ppcmd = src;

    return (quote);
}

char z_shell_make_argv(size_t* argc, char const** argv, char* cmd,
                       uint8_t max_argc) {
    char quote = 0;
    char c;

    *argc = 0;
    do {
        c = *cmd;
        if (c == '\0') {
            break;
        }

        if (isspace((int)c) != 0) {
            *cmd++ = '\0';
            continue;
        }

        argv[*argc] = cmd;
        ++(*argc);
        if (*argc == max_argc) {
            break;
        }
        quote = make_argv(&cmd);
    } while (true);

    return (quote);
}

void z_shell_pattern_remove(char* buff, uint16_t* buff_len, char const* pattern) {
    char* pattern_addr = strstr(buff, pattern);
    size_t shift;
    size_t pattern_len = z_shell_strlen(pattern);

    if (!pattern_addr) {
        return;
    }

    if ((pattern_addr > buff) &&
        (pattern_addr[-1] == ' ')) {
        pattern_len++;  /* space needs to be removed as well */
        pattern_addr--; /* set pointer to space */
    }

    shift = z_shell_strlen(pattern_addr) - pattern_len + 1; /* +1 for EOS */
    *buff_len -= (uint16_t)pattern_len;

    memmove(pattern_addr, pattern_addr + pattern_len, shift);
}

static inline uint32_t shell_root_cmd_count(void) {
    size_t len;

    TYPE_SECTION_COUNT(union shell_cmd_entry, shell_root_cmds, &len);

    return (len);
}

/* Function returning pointer to parent command matching requested syntax. */
const struct shell_static_entry* root_cmd_find(char const* syntax) {
    const size_t cmd_count = shell_root_cmd_count();
    const union shell_cmd_entry* cmd;

    for (size_t cmd_idx = 0; cmd_idx < cmd_count; ++cmd_idx) {
        cmd = shell_root_cmd_get(cmd_idx);
        if (strcmp(syntax, cmd->entry->syntax) == 0) {
            return (cmd->entry);
        }
    }

    return (NULL);
}

const struct shell_static_entry* z_shell_cmd_get(
                    const struct shell_static_entry* parent,
                    size_t idx,
                    struct shell_static_entry* dloc) {
    const struct shell_static_entry* res = NULL;

    if (parent == NULL) {
        return (idx < shell_root_cmd_count()) ?
                shell_root_cmd_get(idx)->entry : NULL;
    }

    __ASSERT_NO_MSG(dloc != NULL);

    if (IS_ENABLED(CONFIG_SHELL_REMOTE) && (parent->args.remote_cmd)) {
        /* Remote command */
        return z_shell_remote_cmd_get(parent, idx, dloc);
    }

    if (parent->subcmd) {
        if (is_dynamic_cmd(parent->subcmd)) {
            const union shell_cmd_entry* subcmd = parent->subcmd;

            memset(dloc, 0, sizeof(*dloc));
            subcmd->dynamic_get(idx, dloc);
            if (dloc->syntax != NULL) {
                res = dloc;
            }
        }
        else {
            const struct shell_static_entry* entry_list;

            if (is_section_cmd(parent->subcmd)) {
                /* First element is null */
                entry_list =
                    (const struct shell_static_entry*)parent->subcmd;
                idx++;
            }
            else {
                entry_list = parent->subcmd->entry;
            }

            if (entry_list[idx].syntax != NULL) {
                res = &entry_list[idx];
            }
        }
    }

    return (res);
}

/* Function returns pointer to a command matching given pattern.
 *
 * @param cmd Pointer to commands array that will be searched.
 * @param lvl Root command indicator. If set to 0 shell will search
 *            for pattern in parent commands.
 * @param cmd_str Command pattern to be found.
 * @param dloc Shell static command descriptor.
 *
 * @return Pointer to found command.
 */
const struct shell_static_entry* z_shell_find_cmd(
                    const struct shell_static_entry* parent,
                    char const* cmd_str,
                    struct shell_static_entry* dloc) {
    const struct shell_static_entry* entry;
    struct shell_static_entry parent_cpy;
    size_t idx = 0;

    /* Dynamic command operates on shared memory. If we are processing two
     * dynamic commands at the same time (current and subcommand) they
     * will operate on the same memory region what can cause undefined
     * behaviour.
     * Hence we need a separate memory for each of them.
     */
    if (parent) {
        memcpy(&parent_cpy, parent, sizeof(struct shell_static_entry));
        parent = &parent_cpy;
    }

    while ((entry = z_shell_cmd_get(parent, idx++, dloc)) != NULL) {
        if (strcmp(cmd_str, entry->syntax) == 0) {
            return (entry);
        }
    }

    return (NULL);
}

/* Function returns pointer to a command matching given alias.
 *
 * @param cmd_str  Command pattern to be found.
 * @param output   The actual command to execute instead of the alias.
 *
 * @return 0 if alias was found and output is set, -ENOENT if alias was
 *         not found and -ENOTSUP if aliases are not supported.
 */
int z_shell_find_alias(char const* cmd_str, char const** output) {
    #if defined(CONFIG_SHELL_ALIASES)
    int idx = 0;

    while (shell_aliases[idx].alias != NULL) {
        if (strcmp(shell_aliases[idx].alias, cmd_str) == 0) {
            *output = shell_aliases[idx].command;
            return (0);
        }

        idx++;
    }

    return (-ENOENT);
    #else
    ARG_UNUSED(cmd_str);
    ARG_UNUSED(output);
    return (-ENOTSUP);
    #endif
}

int z_shell_expand_alias(char* cmd_buf, size_t cmd_buf_size) {
    #if defined(CONFIG_SHELL_ALIASES)
    char const* alias = NULL;
    char* first_space = strstr(cmd_buf, " ");
    char* remaining_cmd = first_space ? first_space + 1 : NULL;
    size_t alias_len;
    size_t cmd_buf_len;
    size_t separator_len;
    size_t new_cmd_len;
    int ret;

    if (first_space != NULL) {
        /* Temporarily terminate command buffer at first space to get root
         * command for alias search.
         */
        *first_space = '\0';
    }

    ret = z_shell_find_alias(cmd_buf, &alias);
    if ((ret != 0) || (alias == NULL)) {
        if (first_space != NULL) {
            *first_space = ' ';
        }

        return (ret);
    }

    alias_len     = z_shell_strlen(alias);
    cmd_buf_len   = z_shell_strlen(remaining_cmd);
    separator_len = (remaining_cmd != NULL) ? 1U : 0U;
    new_cmd_len   = alias_len + separator_len + cmd_buf_len + 1U;

    if (new_cmd_len > cmd_buf_size) {
        if (first_space != NULL) {
            *first_space = ' ';
        }

        return (-E2BIG);
    }

    /* Move the part of command buffer after root command to the end of the
     * alias.
     */
    if (remaining_cmd != NULL) {
        memmove(cmd_buf + alias_len + 1, remaining_cmd, cmd_buf_len + 1);
    }

    /* Copy alias to the beginning of command buffer. */
    memcpy(cmd_buf, alias, alias_len);

    if (remaining_cmd == NULL) {
        cmd_buf[alias_len] = '\0';
    }
    else {
        cmd_buf[alias_len] = ' ';
    }

    return (0);
    #else
    ARG_UNUSED(cmd_buf);
    ARG_UNUSED(cmd_buf_size);
    return (-ENOTSUP);
    #endif
}

const struct shell_static_entry* z_shell_get_last_command(
                    const struct shell_static_entry* entry,
                    size_t argc,
                    char const* argv[],
                    size_t* match_arg,
                    struct shell_static_entry* dloc,
                    bool only_static) {
    struct shell_static_entry const* prev_entry;

    *match_arg = Z_SHELL_CMD_ROOT_LVL;

    while (*match_arg < argc) {
        if (IS_ENABLED(CONFIG_SHELL_WILDCARD)) {
            /* ignore wildcard argument */
            if (z_shell_has_wildcard(argv[*match_arg])) {
                (*match_arg)++;
                continue;
            }
        }

        prev_entry = entry;
        entry = z_shell_find_cmd(entry, argv[*match_arg], dloc);
        if (entry) {
            (*match_arg)++;
        }
        else {
            entry = prev_entry;
            break;
        }

        if (only_static && (entry == dloc)) {
            (*match_arg)--;
            return (NULL);
        }
    }

    return (entry);
}

#if (__GTEST == 0) /* #CUSTOM@NDRS */
int shell_set_root_cmd(char const* cmd) {
    const struct shell_static_entry* entry;

    entry = cmd ? root_cmd_find(cmd) : NULL;

    if (cmd && (entry == NULL)) {
        return (-EINVAL);
    }

    STRUCT_SECTION_FOREACH(shell, sh) {
        sh->ctx->selected_cmd = entry;
    }

    return (0);
}
#endif

void z_shell_spaces_trim(char* str) {
    uint_fast16_t len   = z_shell_strlen(str);
    uint_fast16_t shift = 0U;

    if (len == 0U) {
        return;
    }

    for (uint_fast16_t i = 0U; i < (len - 1U); i++) {
        if (isspace((int)str[i]) != 0) {
            for (uint_fast16_t j = i + 1U; j < len; j++) {
                if (isspace((int)str[j]) != 0) {
                    shift++;
                    continue;
                }

                if (shift > 0U) {
                    /* +1 for EOS */
                    memmove(&str[i + 1U],
                            &str[j],
                            (len - j) + 1U);
                    len -= shift;
                    shift = 0U;
                }
                break;
            }
        }
    }
}

/** @brief Remove white chars from beginning and end of command buffer.
 *
 */
static void buffer_trim(char* buff, uint16_t* buff_len) {
    size_t tmp_len;
    size_t i = 0U;

    /* no command in the buffer */
    if (buff[0] == '\0') {
        return;
    }

    tmp_len = *buff_len;
    while (isspace((int)buff[tmp_len - 1U]) != 0) {
        tmp_len -= 1U;
        if (tmp_len == 0U) {
            buff[0] = '\0';
            *buff_len = 0U;
            return;
        }
    }
    buff[tmp_len] = '\0';

    /* Counting whitespace characters starting from beginning of the
     * command.
     */
    while (isspace((int)buff[i++]) != 0) {
        /* pass */
    }

    /* Removing counted whitespace characters. */
    if (--i > 0) {
        memmove(buff, buff + i, (tmp_len + 1U) - i); /* +1 for '\0' */
        tmp_len = tmp_len - i;
    }
    *buff_len = (uint16_t)tmp_len;
}

void z_shell_cmd_trim(struct shell const* sh) {
    buffer_trim(sh->ctx->cmd_buff, &sh->ctx->cmd_buff_len);
    sh->ctx->cmd_buff_pos = sh->ctx->cmd_buff_len;
}

enum shell_device_status {
    SHELL_DEVICE_STATUS_ANY,
    SHELL_DEVICE_STATUS_READY,
    SHELL_DEVICE_STATUS_NON_READY
};

static struct device const* shell_device_internal(size_t idx,
                                                  char const* prefix,
                                                  shell_device_filter_t filter,
                                                  enum shell_device_status status) {
    size_t match_idx = 0;
    struct device const* dev;
    size_t len = z_device_get_all_static(&dev);
    struct device const* dev_end = (dev + len);
    size_t prefix_len = z_shell_strlen(prefix);

    while (dev < dev_end) {
        if (((status == SHELL_DEVICE_STATUS_ANY) ||
             ((status == SHELL_DEVICE_STATUS_READY) && device_is_ready(dev)) ||
             ((status == SHELL_DEVICE_STATUS_NON_READY) && !device_is_ready(dev))) &&
            (z_shell_strlen(dev->name) != 0U) &&
            ((prefix == NULL) || (strncmp(prefix, dev->name, prefix_len) == 0)) &&
            ((filter == NULL) || filter(dev))) {
            if (match_idx == idx) {
                return (dev);
            }
            ++match_idx;
        }
        ++dev;
    }

    return (NULL);
}

struct device const* shell_device_filter(size_t idx,
                                         shell_device_filter_t filter) {
    return shell_device_internal(idx, NULL, filter,
                                 SHELL_DEVICE_STATUS_READY);
}

struct device const* shell_device_lookup(size_t idx,
                                         char const* prefix) {
    return shell_device_internal(idx, prefix, NULL,
                                 SHELL_DEVICE_STATUS_READY);
}

struct device const* shell_device_lookup_all(size_t idx,
                                             char const* prefix) {
    return shell_device_internal(idx, prefix, NULL,
                                 SHELL_DEVICE_STATUS_ANY);
}

struct device const* shell_device_lookup_non_ready(size_t idx,
                                                   char const* prefix) {
    return shell_device_internal(idx, prefix, NULL,
                                 SHELL_DEVICE_STATUS_NON_READY);
}

struct device const* shell_device_get_binding(const char* name) {
    struct device const* dev = device_get_binding(name);

    if (IS_ENABLED(CONFIG_DEVICE_DT_METADATA) && (dev == NULL)) {
        dev = device_get_by_dt_nodelabel(name);
    }

    return (dev);
}

#ifdef CONFIG_DEVICE_DT_METADATA
static inline bool device_has_nodelabel(struct device const* dev,
                                        const char* name) {
    const struct device_dt_nodelabels* nl;

    nl = device_get_dt_nodelabels(dev);
    if (nl != NULL) {
        size_t name_len = strlen(name);
        size_t i;

        for (i = 0; i < nl->num_nodelabels; i++) {
            const char* dev_nl = nl->nodelabels[i];

            if ((strlen(dev_nl) == name_len) &&
                (strcmp(name, dev_nl) == 0)) {
                return (true);
            }
        }
    }

    return (false);
}
#else
#define device_has_nodelabel(...) false
#endif /* CONFIG_DEVICE_DT_METADATA */

struct device const* shell_device_get_binding_all(const char* name) {
    struct device const* dev;
    size_t len = z_device_get_all_static(&dev);
    struct device const* dev_end = dev + len;
    size_t name_len = z_shell_strlen(name);

    if (name_len != 0U) {
        for (; dev < dev_end; dev++) {
            if (((dev->name != NULL)
                 && (strlen(dev->name) == name_len)
                 && (strcmp(name, dev->name) == 0))
                || device_has_nodelabel(dev, name)) {
                return (dev);
            }
        }
    }

    return (NULL);
}

long shell_strtol(char const* str, int base, int* err) {
    long val;
    char* endptr;

    errno = 0;
    val = strtol(str, &endptr, base);
    if (errno == ERANGE) {
        *err = -ERANGE;
        return (0);
    }
    else if (errno || (endptr == str) || *endptr) {
        *err = -EINVAL;
        return (0);
    }

    return (val);
}

unsigned long shell_strtoul(char const* str, int base, int* err) {
    unsigned long val;
    char* endptr;

    if (*str == '-') {
        *err = -EINVAL;
        return (0);
    }

    errno = 0;
    val = strtoul(str, &endptr, base);
    if (errno == ERANGE) {
        *err = -ERANGE;
        return (0);
    }
    else if (errno || (endptr == str) || *endptr) {
        *err = -EINVAL;
        return (0);
    }

    return (val);
}

unsigned long long shell_strtoull(char const* str, int base, int* err) {
    unsigned long long val;
    char* endptr;

    if (*str == '-') {
        *err = -EINVAL;
        return (0);
    }

    errno = 0;
    val = strtoull(str, &endptr, base);
    if (errno == ERANGE) {
        *err = -ERANGE;
        return (0);
    }
    else if (errno || (endptr == str) || *endptr) {
        *err = -EINVAL;
        return (0);
    }

    return (val);
}

bool shell_strtobool(char const* str, int base, int* err) {
    if (!strcmp(str, "on") || !strcmp(str, "enable") || !strcmp(str, "true")) {
        return (true);
    }

    if (!strcmp(str, "off") || !strcmp(str, "disable") || !strcmp(str, "false")) {
        return (false);
    }

    return shell_strtoul(str, base, err);
}

void z_shell_hexdump_line_format(char* buf, size_t size, unsigned int offset, uint8_t const* data,
                                 size_t len) {
    size_t pos;

    __ASSERT_NO_MSG(size >= Z_SHELL_HEXDUMP_LINE_SIZE);
    __ASSERT_NO_MSG(len <= SHELL_HEXDUMP_BYTES_IN_LINE);

    pos = snprintk(buf, size, "%08X: ", offset);

    for (size_t i = 0U; i < SHELL_HEXDUMP_BYTES_IN_LINE; i++) {
        if ((i > 0U) && ((i % 8U) == 0U)) {
            buf[pos++] = ' ';
        }

        if (i < len) {
            pos += snprintk(&buf[pos], size - pos, "%02X ", data[i]);
        }
        else {
            pos += snprintk(&buf[pos], size - pos, "   ");
        }
    }

    buf[pos++] = '|';

    for (size_t i = 0U; i < SHELL_HEXDUMP_BYTES_IN_LINE; i++) {
        if ((i > 0U) && ((i % 8U) == 0U)) {
            buf[pos++] = ' ';
        }

        if (i < len) {
            buf[pos++] = (isprint((int)data[i]) != 0) ? (char)data[i] : '.';
        }
        else {
            buf[pos++] = ' ';
        }
    }

    buf[pos++] = '|';
    buf[pos]   = '\0';
}

void shell_hexdump_line_width(struct shell const* sh, unsigned int offset,
                              uint8_t const* data, size_t len, uint8_t width) {
    uint8_t group_size = ((width & 7) != 0) ? 1 : (width / 8);
    size_t i;

    __ASSERT_NO_MSG(sh);

    shell_fprintf_normal(sh, "%08X: ", offset);

    /* Print hex values with width-based grouping */
    for (i = 0; i < SHELL_HEXDUMP_BYTES_IN_LINE; i++) {
        if (i < len) {
            shell_fprintf_normal(sh, "%02X", data[i]);
        }
        else {
            shell_fprintf_normal(sh, "  ");
        }

        /* Add space after each group or at line end; double space at mid-line */
        if ((((i + 1) % group_size) == 0) ||
            ((i + 1) >= SHELL_HEXDUMP_BYTES_IN_LINE)) {
            shell_fprintf_normal(sh, ((i + 1) == 8) ? "  " : " ");
        }
    }

    shell_fprintf_normal(sh, "|");

    for (i = 0; i < SHELL_HEXDUMP_BYTES_IN_LINE; i++) {
        if ((i > 0) && ((i % 8) == 0)) {
            shell_fprintf_normal(sh, " ");
        }

        if (i < len) {
            char c = data[i];

            shell_fprintf_normal(sh, "%c",
                                 (isprint((int)c) != 0) ? c : '.');
        }
        else {
            shell_fprintf_normal(sh, " ");
        }
    }

    shell_print(sh, "|");
}

void shell_hexdump_line(struct shell const* sh, unsigned int offset,
                        uint8_t const* data, size_t len) {
    __ASSERT_NO_MSG(sh);

    size_t i;

    shell_fprintf_normal(sh, "%08X: ", offset);

    for (i = 0; i < SHELL_HEXDUMP_BYTES_IN_LINE; i++) {
        if (i > 0 && !(i % 8)) {
            shell_fprintf_normal(sh, " ");
        }

        if (i < len) {
            shell_fprintf_normal(sh, "%02X ",
                                 data[i] & 0xFF);
        }
        else {
            shell_fprintf_normal(sh, "   ");
        }
    }

    shell_fprintf_normal(sh, "|");

    for (i = 0; i < SHELL_HEXDUMP_BYTES_IN_LINE; i++) {
        if (i > 0 && !(i % 8)) {
            shell_fprintf_normal(sh, " ");
        }

        if (i < len) {
            char c = data[i];

            shell_fprintf_normal(sh, "%c",
                                 isprint((int)c) != 0 ? c : '.');
        }
        else {
            shell_fprintf_normal(sh, " ");
        }
    }

    shell_print(sh, "|");
}

void shell_hexdump(struct shell const* sh, uint8_t const* data, size_t len) {
    __ASSERT_NO_MSG(sh);

    uint8_t const* p = data;
    size_t line_len;

    while (len) {
        line_len = MIN(len, SHELL_HEXDUMP_BYTES_IN_LINE);

        shell_hexdump_line(sh, (p - data), p, line_len);

        len -= line_len;
        p += line_len;
    }
}
