/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <ctype.h>
#include <stdlib.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/minmax.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_remote.h>
#if defined(CONFIG_SHELL_BACKEND_DUMMY)
#include <zephyr/shell/shell_dummy.h>
#endif
#include "shell_ops.h"
#include "shell_help.h"
#include "shell_utils.h"
#include "shell_vt100.h"
#include "shell_wildcard.h"

/* 2 == 1 char for cmd + 1 char for '\0' */
#if (CONFIG_SHELL_CMD_BUFF_SIZE < 2)
#error too small CONFIG_SHELL_CMD_BUFF_SIZE
#endif

#if (CONFIG_SHELL_PRINTF_BUFF_SIZE < 1)
#error too small SHELL_PRINTF_BUFF_SIZE
#endif

#define SHELL_MSG_CMD_NOT_FOUND     ": command not found"
#define SHELL_MSG_BACKEND_NOT_ACTIVE \
        "WARNING: A print request was detected on not active shell backend.\n"
#define SHELL_MSG_TOO_MANY_ARGS     "Too many arguments in the command.\n"
#define SHELL_INIT_OPTION_PRINTER   (NULL)
#if (CONFIG_SHELL_TX_TIMEOUT_MS == 0)
#define SHELL_TX_MTX_TIMEOUT        K_FOREVER
#else
#define SHELL_TX_MTX_TIMEOUT        K_MSEC(CONFIG_SHELL_TX_TIMEOUT_MS)
#endif

#define SHELL_THREAD_PRIORITY \
    COND_CODE_1(CONFIG_SHELL_THREAD_PRIORITY_OVERRIDE, \
                (CONFIG_SHELL_THREAD_PRIORITY), (K_LOWEST_APPLICATION_THREAD_PRIO))

BUILD_ASSERT((SHELL_THREAD_PRIORITY >= K_HIGHEST_APPLICATION_THREAD_PRIO) &&
             (SHELL_THREAD_PRIORITY <= K_LOWEST_APPLICATION_THREAD_PRIO),
             "Invalid range for thread priority");

BUILD_ASSERT(CONFIG_SHELL_BYPASS_READ_BUF_SIZE < CONFIG_SHELL_STACK_SIZE,
             "Bypass buffer size must be smaller than shell stack size");

#if defined(CONFIG_SHELL_ALIASES)
/* We have one alias defined by default. */
const struct shell_alias shell_aliases[] = {
    { "?", "help" },

#if defined(CONFIG_SHELL_ALIASES_HAS_FILE)
#include <generated-shell-aliases.inc>
#endif

    /* NULL is used to mark the end of the array */
    { NULL, NULL }
};
#endif /* CONFIG_SHELL_ALIASES */

static inline void receive_state_change(struct shell const* sh,
                                        enum shell_receive_state state) {
    sh->ctx->receive_state = state;
}

static void cmd_buffer_clear(struct shell const* sh) {
    struct shell_ctx* ctx = sh->ctx;

    ctx->cmd_buff[0]  = '\0'; /* clear command buffer */
    ctx->cmd_buff_pos = 0;
    ctx->cmd_buff_len = 0;
}

static void shell_internal_help_print(struct shell const* sh) {
    if (!IS_ENABLED(CONFIG_SHELL_HELP)) {
        return;
    }

    z_shell_help_cmd_print(sh, &sh->ctx->active_cmd);
    z_shell_help_subcmd_print(sh, &sh->ctx->active_cmd,
                              "Subcommands:\n");
}

/**
 * @brief Prints error message on wrong argument count.
 *      Optionally, printing help on wrong argument count.
 *
 * @param[in] shell      Pointer to the shell instance.
 * @param[in] arg_cnt_ok Flag indicating valid number of arguments.
 *
 * @return 0       if check passed
 * @return -EINVAL if wrong argument count
 */
static int cmd_precheck(struct shell const* sh,
                        bool arg_cnt_ok) {
    if (!arg_cnt_ok) {
        z_shell_fprintf(sh, SHELL_ERROR,
                        "%s: wrong parameter count\n",
                        sh->ctx->active_cmd.syntax);

        if (IS_ENABLED(CONFIG_SHELL_HELP_ON_WRONG_ARGUMENT_COUNT)) {
            shell_internal_help_print(sh);
        }

        return (-EINVAL);
    }

    return (0);
}

/* Print prompt if shell is active and not in bypass mode. */
static void cond_print_prompt(struct shell const* sh) {
    struct shell_ctx* ctx = sh->ctx;

    if ((ctx->state == SHELL_STATE_ACTIVE) && !ctx->bypass) {
        cmd_buffer_clear(sh);
        if (z_flag_print_noinit_get(sh)) {
            z_shell_fprintf(sh, SHELL_WARNING, "%s",
                            SHELL_MSG_BACKEND_NOT_ACTIVE);
            z_flag_print_noinit_set(sh, false);
        }

        z_shell_print_prompt_and_cmd(sh);
    }
}

static inline void state_set(struct shell const* sh, enum shell_state state) {
    sh->ctx->state = state;
}

static inline enum shell_state state_get(struct shell const* sh) {
    return (sh->ctx->state);
}

static inline const struct shell_static_entry*
selected_cmd_get(struct shell const* sh) {
    if (IS_ENABLED(CONFIG_SHELL_CMDS_SELECT) ||
        (CONFIG_SHELL_CMD_ROOT[0] != 0)) {
        return (sh->ctx->selected_cmd);
    }

    return (NULL);
}

static void tab_item_print(struct shell const* sh, char const* option,
                           size_t longest_option) {
    static char const* tab = "  ";
    static size_t const tab_len = 2U;
    struct shell_vt100_ctx* vt100_ctx = &sh->ctx->vt100_ctx;
    size_t columns;
    size_t diff;

    /* Function initialization has been requested. */
    if (option == NULL) {
        vt100_ctx->printed_cmd = 0;
        return;
    }

    longest_option += tab_len;

    /* No room for a column, also when the terminal is narrower than the indentation. */
    if (vt100_ctx->cons.terminal_wid < (longest_option + tab_len)) {
        z_shell_fprintf(sh, SHELL_OPTION, "\n%s%s", tab, option);
        return;
    }

    columns = (vt100_ctx->cons.terminal_wid - tab_len) / longest_option;
    diff = longest_option - z_shell_strlen(option);

    if ((vt100_ctx->printed_cmd % columns) == 0U) {
        z_shell_fprintf(sh, SHELL_OPTION, "\n%s%s", tab, option);
    }
    else {
        z_shell_fprintf(sh, SHELL_OPTION, "%s", option);
    }
    vt100_ctx->printed_cmd++;

    z_shell_op_cursor_horiz_move(sh, diff);
}

static void history_purge(struct shell const* sh) {
    if (!IS_ENABLED(CONFIG_SHELL_HISTORY)) {
        return;
    }

    z_shell_history_purge(sh->history);
}

static void history_mode_exit(struct shell const* sh) {
    if (!IS_ENABLED(CONFIG_SHELL_HISTORY)) {
        return;
    }

    z_flag_history_exit_set(sh, false);
    z_shell_history_mode_exit(sh->history);
}

static void history_put(struct shell const* sh, uint8_t* line, size_t length) {
    if (!IS_ENABLED(CONFIG_SHELL_HISTORY)) {
        return;
    }

    z_shell_history_put(sh->history, line, length);
}

static void history_handle(struct shell const* sh, bool up) {
    struct shell_ctx* ctx = sh->ctx;
    bool history_mode;
    uint16_t len;

    /* optional feature */
    if (!IS_ENABLED(CONFIG_SHELL_HISTORY)) {
        return;
    }

    /* No history when capturing user input */
    if (ctx->readline_state != SHELL_READLINE_INACTIVE) {
        return;
    }

    /* Checking if history process has been stopped */
    if (z_flag_history_exit_get(sh)) {
        z_flag_history_exit_set(sh, false);
        z_shell_history_mode_exit(sh->history);
    }

    /* Backup command if history is entered */
    if (!z_shell_history_active(sh->history)) {
        if (up) {
            uint16_t cmd_len = z_shell_strlen(ctx->cmd_buff);

            if (cmd_len) {
                strlcpy(ctx->temp_buff, ctx->cmd_buff, sizeof(ctx->temp_buff));
            }
            else {
                ctx->temp_buff[0] = '\0';
            }
        }
        else {
            /* Pressing 'down' not in history mode has no effect. */
            return;
        }
    }

    /* Start by checking if history is not empty. */
    history_mode = z_shell_history_get(sh->history, up,
                                       (uint8_t*)ctx->cmd_buff, &len);

    /* On exiting history mode print backed up command. */
    if (!history_mode) {
        strlcpy(ctx->cmd_buff, ctx->temp_buff, sizeof(ctx->cmd_buff));
        len = z_shell_strlen(ctx->cmd_buff);
    }

    z_shell_op_cursor_home_move(sh);
    z_clear_eos(sh);
    z_shell_print_cmd(sh);
    ctx->cmd_buff_pos = len;
    ctx->cmd_buff_len = len;
    z_shell_op_cond_next_line(sh);
}

static inline uint16_t completion_space_get(struct shell const* sh) {
    uint16_t space = ((CONFIG_SHELL_CMD_BUFF_SIZE - 1) -
                      sh->ctx->cmd_buff_len);

    return (space);
}

static bool alias_expansion_needed(char const* cmd, int trailing_space) {
    char const* cursor = cmd;

    while ((*cursor != '\0') && (isspace((int)*cursor) != 0)) {
        cursor++;
    }

    if (*cursor == '\0') {
        return (false);
    }

    if (trailing_space != 0) {
        return (true);
    }

    while ((*cursor != '\0') && (isspace((int)*cursor) == 0)) {
        cursor++;
    }

    while ((*cursor != '\0') && (isspace((int)*cursor) != 0)) {
        cursor++;
    }

    return (*cursor != '\0');
}

static bool command_starts_with(char const* cmd, char const* syntax) {
    char const* cursor = cmd;
    size_t len = strlen(syntax);

    while ((*cursor != '\0') && (isspace((int)*cursor) != 0)) {
        cursor++;
    }

    if (strncmp(cursor, syntax, len) != 0) {
        return (false);
    }

    return ((cursor[len] == '\0') || (isspace((int)cursor[len]) != 0));
}

static bool __maybe_unused command_root_get(char const* cmd, char* root_cmd,
                                            size_t root_cmd_size) {
    char const* first_space = strstr(cmd, " ");
    size_t cmd_len = first_space ? (size_t)(first_space - cmd)
                                 : strlen(cmd);

    if ((cmd_len == 0U) || (cmd_len >= root_cmd_size)) {
        return (false);
    }

    memcpy(root_cmd, cmd, cmd_len);
    root_cmd[cmd_len] = '\0';

    return (true);
}

/* Prepare arguments and return number of space available for completion. */
static bool tab_prepare(struct shell const* sh,
                        const struct shell_static_entry** cmd,
                        char const*** argv, size_t* argc,
                        size_t* complete_arg_idx,
                        bool* alias_completion,
                        struct shell_static_entry* d_entry) {
    struct shell_ctx* ctx = sh->ctx;
    uint16_t compl_space = completion_space_get(sh);
    size_t search_argc;
    bool select_cmd;
    bool strip_select_cmd = false;
    int space;
    int ret;

    if (compl_space == 0U) {
        return (false);
    }

    /* Copy command from its beginning to cursor position. */
    memcpy(ctx->temp_buff, ctx->cmd_buff, ctx->cmd_buff_pos);
    ctx->temp_buff[ctx->cmd_buff_pos] = '\0';

    /* If last command is not completed (followed by space) it is treated
     * as uncompleted one.
     */
    space = (ctx->cmd_buff_pos > 0) ?
        isspace((int)ctx->cmd_buff[ctx->cmd_buff_pos - 1]) : 0;

    select_cmd = (IS_ENABLED(CONFIG_SHELL_CMDS_SELECT) || (CONFIG_SHELL_CMD_ROOT[0] != 0)) &&
                 !z_shell_in_select_mode(sh) &&
                 command_starts_with(ctx->temp_buff, "select");

    *alias_completion = !select_cmd;

    if (*alias_completion &&
        alias_expansion_needed(ctx->temp_buff, space)) {
        ret = z_shell_expand_alias(ctx->temp_buff,
                                   sizeof(ctx->temp_buff));
        ARG_UNUSED(ret);
    }

    /* Create argument list. */
    (void) z_shell_make_argv(argc, *argv, ctx->temp_buff,
                             CONFIG_SHELL_ARGC_MAX);

    size_t argc_val = *argc;

    if (argc_val > CONFIG_SHELL_ARGC_MAX) {
        return (false);
    }

    /* terminate arguments with NULL */
    (*argv)[argc_val] = NULL;

    if (select_cmd && (*argc > 0) && (strcmp("select", (*argv)[0]) == 0)) {
        *argv = *argv + 1;
        argc_val--;
        *argc = argc_val;
        strip_select_cmd = true;
    }

    *alias_completion = !strip_select_cmd;

    /* root command completion */
    if ((argc_val == 0) || ((space == 0) && (argc_val == 1))) {
        *complete_arg_idx = Z_SHELL_CMD_ROOT_LVL;
        *cmd = selected_cmd_get(sh);
        return (true);
    }

    search_argc = space ? argc_val : argc_val - 1;

    *cmd = z_shell_get_last_command(selected_cmd_get(sh), search_argc,
                                    *argv, complete_arg_idx, d_entry,
                                    false);

    /* if search_argc == 0 (empty command line) shell_get_last_command will
     * return NULL tab is allowed, otherwise not.
     */
    if ((*cmd == NULL) && (search_argc != 0)) {
        return (false);
    }

    return (true);
}

static inline bool is_completion_candidate(char const* candidate,
                                           char const* str, size_t len) {
    if (len == 0U) {
        return (true);
    }

    return (strncmp(candidate, str, len) == 0) ? true : false;
}

static bool __maybe_unused root_alias_is_unique(struct shell_static_entry const* cmd,
                                                char const* alias_name,
                                                size_t alias_idx) {
    #if defined(CONFIG_SHELL_ALIASES)
    struct shell_static_entry dloc;
    size_t idx = 0;

    if (z_shell_find_cmd(cmd, alias_name, &dloc) != NULL) {
        return (false);
    }

    while (idx < alias_idx) {
        if ((shell_aliases[idx].alias != NULL) &&
            (strcmp(shell_aliases[idx].alias, alias_name) == 0)) {
            return (false);
        }

        idx++;
    }

    return (true);
    #else
    ARG_UNUSED(cmd);
    ARG_UNUSED(alias_name);
    ARG_UNUSED(alias_idx);
    return (false);
    #endif
}

static bool __maybe_unused root_alias_target_exists(struct shell_static_entry const* cmd,
                                                    char const* alias_command) {
    #if defined(CONFIG_SHELL_ALIASES)
    struct shell_static_entry dloc;
    char root_cmd[CONFIG_SHELL_CMD_BUFF_SIZE];

    if (!command_root_get(alias_command, root_cmd, sizeof(root_cmd))) {
        return (false);
    }

    return (z_shell_find_cmd(cmd, root_cmd, &dloc) != NULL);
    #else
    ARG_UNUSED(cmd);
    ARG_UNUSED(alias_command);
    return (false);
    #endif
}

static bool __maybe_unused root_alias_completion_candidate(struct shell_static_entry const* cmd,
                                                           char const* incompl_cmd,
                                                           size_t incompl_cmd_len,
                                                           size_t alias_idx) {
    #if defined(CONFIG_SHELL_ALIASES)
    const struct shell_alias* alias = &shell_aliases[alias_idx];

    if ((alias->alias == NULL) || (alias->command == NULL)) {
        return (false);
    }

    if (!root_alias_is_unique(cmd, alias->alias, alias_idx)) {
        return (false);
    }

    if (!root_alias_target_exists(cmd, alias->command)) {
        return (false);
    }

    return is_completion_candidate(alias->alias, incompl_cmd,
                                   incompl_cmd_len);
    #else
    ARG_UNUSED(cmd);
    ARG_UNUSED(incompl_cmd);
    ARG_UNUSED(incompl_cmd_len);
    ARG_UNUSED(alias_idx);
    return (false);
    #endif
}

static bool __maybe_unused alias_collision_exists(struct shell_static_entry const* cmd,
                                                  char const* cmd_buf,
                                                  char* root_cmd,
                                                  size_t root_cmd_size) {
    #if defined(CONFIG_SHELL_ALIASES)
    char const* alias = NULL;
    struct shell_static_entry dloc;
    int ret;

    if (!command_root_get(cmd_buf, root_cmd, root_cmd_size)) {
        return (false);
    }

    ret = z_shell_find_alias(root_cmd, &alias);
    if ((ret != 0) || (alias == NULL)) {
        return (false);
    }

    return (z_shell_find_cmd(cmd, root_cmd, &dloc) != NULL);
    #else
    ARG_UNUSED(cmd);
    ARG_UNUSED(cmd_buf);
    ARG_UNUSED(root_cmd);
    ARG_UNUSED(root_cmd_size);
    return (false);
    #endif
}

static void find_root_completion_candidates(struct shell_static_entry const* cmd,
                                            char const* incompl_cmd,
                                            char const** first_match,
                                            size_t* cnt,
                                            size_t* longest) {
    struct shell_static_entry const* candidate;
    struct shell_static_entry dloc;
    size_t incompl_cmd_len = z_shell_strlen(incompl_cmd);
    size_t idx = 0;

    *first_match = NULL;
    *longest = 0U;
    *cnt = 0U;

    while ((candidate = z_shell_cmd_get(cmd, idx++, &dloc)) != NULL) {
        if (!is_completion_candidate(candidate->syntax, incompl_cmd,
                                     incompl_cmd_len)) {
            continue;
        }

        *longest = z_max(strlen(candidate->syntax), *longest);
        if (*cnt == 0U) {
            *first_match = candidate->syntax;
        }

        (*cnt)++;
    }

    #if defined(CONFIG_SHELL_ALIASES)
    idx = 0;
    while (shell_aliases[idx].alias != NULL) {
        if (!root_alias_completion_candidate(cmd, incompl_cmd,
                                             incompl_cmd_len, idx)) {
            idx++;
            continue;
        }

        *longest = z_max(strlen(shell_aliases[idx].alias), *longest);
        if (*cnt == 0U) {
            *first_match = shell_aliases[idx].alias;
        }

        (*cnt)++;
        idx++;
    }
    #endif
}

static void root_autocomplete(struct shell const* sh,
                              char const* arg,
                              char const* match) {
    struct shell_ctx* ctx = sh->ctx;
    size_t cmd_len = z_shell_strlen(match);
    size_t arg_len = z_shell_strlen(arg);

    if (!IS_ENABLED(CONFIG_SHELL_TAB_AUTOCOMPLETION)) {
        if (cmd_len == arg_len) {
            z_shell_op_char_insert(sh, ' ');
        }

        return;
    }

    if (cmd_len != arg_len) {
        z_shell_op_completion_insert(sh, (match + arg_len),
                                     (cmd_len - arg_len));
    }

    if (isspace((int)ctx->cmd_buff[ctx->cmd_buff_pos]) == 0) {
        if (z_flag_insert_mode_get(sh)) {
            z_flag_insert_mode_set(sh, false);
            z_shell_op_char_insert(sh, ' ');
            z_flag_insert_mode_set(sh, true);
        }
        else {
            z_shell_op_char_insert(sh, ' ');
        }
    }
    else {
        z_shell_op_cursor_move(sh, 1);
    }
}

static void find_completion_candidates(struct shell const* sh,
                                       struct shell_static_entry const* cmd,
                                       char const* incompl_cmd,
                                       size_t* first_idx, size_t* cnt,
                                       size_t* longest) {
    const struct shell_static_entry* candidate;
    struct shell_static_entry dloc;
    size_t incompl_cmd_len;
    size_t idx = 0;
    size_t cnt_val = 0;
    size_t long_val = 0U;

    incompl_cmd_len = z_shell_strlen(incompl_cmd);

    while ((candidate = z_shell_cmd_get(cmd, idx, &dloc)) != NULL) {
        bool is_candidate;
        is_candidate = is_completion_candidate(candidate->syntax,
                                               incompl_cmd, incompl_cmd_len);
        if (is_candidate) {
            long_val = z_max(strlen(candidate->syntax), long_val);
            if (cnt_val == 0) {
                *first_idx = idx;
            }

            cnt_val++;
        }

        idx++;
    }

    *cnt     = cnt_val;
    *longest = long_val;
}

static void autocomplete(struct shell const* sh,
                         const struct shell_static_entry* cmd,
                         char const* arg,
                         size_t subcmd_idx) {
    const struct shell_static_entry* match;
    size_t cmd_len;
    size_t arg_len = z_shell_strlen(arg);
    struct shell_ctx* ctx = sh->ctx;

    /* ctx->active_cmd can be safely used outside of command context
     * to save stack
     */
    match = z_shell_cmd_get(cmd, subcmd_idx, &ctx->active_cmd);
    __ASSERT_NO_MSG(match != NULL);
    cmd_len = z_shell_strlen(match->syntax);

    if (!IS_ENABLED(CONFIG_SHELL_TAB_AUTOCOMPLETION)) {
        /* Add a space if the Tab button is pressed when command is
         * complete.
         */
        if (cmd_len == arg_len) {
            z_shell_op_char_insert(sh, ' ');
        }
        return;
    }

    /* no exact match found */
    if (cmd_len != arg_len) {
        z_shell_op_completion_insert(sh,
                                     (match->syntax + arg_len),
                                     (cmd_len - arg_len));
    }

    /* Next character in the buffer is not 'space'. */
    if (isspace((int)ctx->cmd_buff[ctx->cmd_buff_pos]) == 0) {
        if (z_flag_insert_mode_get(sh)) {
            z_flag_insert_mode_set(sh, false);
            z_shell_op_char_insert(sh, ' ');
            z_flag_insert_mode_set(sh, true);
        }
        else {
            z_shell_op_char_insert(sh, ' ');
        }
    }
    else {
        /*  case:
         * | | -> cursor
         * cons_name $: valid_cmd valid_sub_cmd| |argument  <tab>
         */
        z_shell_op_cursor_move(sh, 1);
        /* result:
         * cons_name $: valid_cmd valid_sub_cmd |a|rgument
         */
    }
}

static size_t str_common(char const* s1, char const* s2, size_t n) {
    size_t common = 0;

    while ((n > 0) && (*s1 == *s2) && (*s1 != '\0')) {
        s1++;
        s2++;
        n--;
        common++;
    }

    return (common);
}

static void tab_options_print(struct shell const* sh,
                              const struct shell_static_entry* cmd,
                              char const* str, size_t first, size_t cnt,
                              size_t longest) {
    const struct shell_static_entry* match;
    size_t str_len = z_shell_strlen(str);
    size_t idx = first;
    struct shell_ctx* ctx = sh->ctx;

    /* Printing all matching commands (options). */
    tab_item_print(sh, SHELL_INIT_OPTION_PRINTER, longest);

    while (cnt) {
        /* ctx->active_cmd can be safely used outside of command
         * context to save stack
         */
        match = z_shell_cmd_get(cmd, idx, &ctx->active_cmd);
        __ASSERT_NO_MSG(match != NULL);
        idx++;
        if (str && match->syntax &&
            !is_completion_candidate(match->syntax, str, str_len)) {
            continue;
        }

        tab_item_print(sh, match->syntax, longest);
        cnt--;
    }

    z_cursor_next_line_move(sh);
    z_shell_print_prompt_and_cmd(sh);
}

static void root_tab_options_print(struct shell const* sh,
                                   struct shell_static_entry const* cmd,
                                   char const* str,
                                   size_t longest) {
    struct shell_static_entry const* match;
    struct shell_static_entry dloc;
    size_t str_len = z_shell_strlen(str);
    size_t idx = 0;

    tab_item_print(sh, SHELL_INIT_OPTION_PRINTER, longest);

    while ((match = z_shell_cmd_get(cmd, idx++, &dloc)) != NULL) {
        if (!is_completion_candidate(match->syntax, str, str_len)) {
            continue;
        }

        tab_item_print(sh, match->syntax, longest);
    }

    #if defined(CONFIG_SHELL_ALIASES)
    idx = 0;
    while (shell_aliases[idx].alias != NULL) {
        if (root_alias_completion_candidate(cmd, str, str_len, idx)) {
            tab_item_print(sh, shell_aliases[idx].alias, longest);
        }

        idx++;
    }
    #endif

    z_cursor_next_line_move(sh);
    z_shell_print_prompt_and_cmd(sh);
}

static uint16_t common_beginning_find(struct shell const* sh,
                                      const struct shell_static_entry* cmd,
                                      char const** str,
                                      size_t first, size_t cnt, uint16_t arg_len) {
    struct shell_static_entry dynamic_entry;
    const struct shell_static_entry* match;
    uint16_t common = UINT16_MAX;
    size_t idx = (first + 1);
    struct shell_ctx* ctx = sh->ctx;

    __ASSERT_NO_MSG(cnt > 1);

    match = z_shell_cmd_get(cmd, first, &dynamic_entry);
    __ASSERT_NO_MSG(match);
    strlcpy(ctx->temp_buff, match->syntax, sizeof(ctx->temp_buff));

    *str = match->syntax;

    while (cnt > 1) {
        struct shell_static_entry dynamic_entry2;
        const struct shell_static_entry* match2;
        int curr_common;

        match2 = z_shell_cmd_get(cmd, idx++, &dynamic_entry2);
        if (match2 == NULL) {
            break;
        }

        curr_common = str_common(ctx->temp_buff, match2->syntax, UINT16_MAX);
        if ((arg_len == 0U) || (curr_common >= arg_len)) {
            --cnt;
            common = (curr_common < common) ? curr_common : common;
        }
    }

    return (common);
}

static uint16_t root_common_beginning_find(struct shell const* sh,
                                           struct shell_static_entry const* cmd,
                                           char const** str,
                                           char const* arg) {
    struct shell_ctx* ctx = sh->ctx;
    struct shell_static_entry const* match;
    struct shell_static_entry dloc;
    size_t arg_len = z_shell_strlen(arg);
    size_t idx = 0;
    uint16_t common = UINT16_MAX;
    bool first = true;

    while ((match = z_shell_cmd_get(cmd, idx++, &dloc)) != NULL) {
        int curr_common;

        if (!is_completion_candidate(match->syntax, arg, arg_len)) {
            continue;
        }

        if (first) {
            strlcpy(ctx->temp_buff, match->syntax, sizeof(ctx->temp_buff));
            *str = match->syntax;
            first = false;
            continue;
        }

        curr_common = str_common(ctx->temp_buff, match->syntax,
                                 UINT16_MAX);
        if ((arg_len == 0U) || (curr_common >= arg_len)) {
            common = (curr_common < common) ? curr_common : common;
        }
    }

    #if defined(CONFIG_SHELL_ALIASES)
    idx = 0;
    while (shell_aliases[idx].alias != NULL) {
        int curr_common;

        if (!root_alias_completion_candidate(cmd, arg, arg_len, idx)) {
            idx++;
            continue;
        }

        if (first) {
            strlcpy(ctx->temp_buff, shell_aliases[idx].alias, sizeof(ctx->temp_buff));
            *str = shell_aliases[idx].alias;
            first = false;
            idx++;
            continue;
        }

        curr_common = str_common(ctx->temp_buff,
                                 shell_aliases[idx].alias, UINT16_MAX);
        if ((arg_len == 0U) || (curr_common >= arg_len)) {
            common = (curr_common < common) ? curr_common : common;
        }

        idx++;
    }
    #endif

    return ((common == UINT16_MAX) ? 0U : common);
}

static void partial_autocomplete(struct shell const* sh,
                                 const struct shell_static_entry* cmd,
                                 char const* arg,
                                 size_t first, size_t cnt) {
    char const* completion;
    uint16_t arg_len = z_shell_strlen(arg);
    uint16_t common  = common_beginning_find(sh, cmd, &completion, first,
                                             cnt, arg_len);

    if (!IS_ENABLED(CONFIG_SHELL_TAB_AUTOCOMPLETION)) {
        return;
    }

    if (common) {
        z_shell_op_completion_insert(sh, &completion[arg_len],
                                     (common - arg_len));
    }
}

static void root_partial_autocomplete(struct shell const* sh,
                                      struct shell_static_entry const* cmd,
                                      char const* arg) {
    char const* completion = NULL;
    uint16_t arg_len = z_shell_strlen(arg);
    uint16_t common = root_common_beginning_find(sh, cmd, &completion, arg);

    if (!IS_ENABLED(CONFIG_SHELL_TAB_AUTOCOMPLETION)) {
        return;
    }

    if (common) {
        z_shell_op_completion_insert(sh, &completion[arg_len],
                                     common - arg_len);
    }
}

static int exec_cmd(struct shell const* sh, size_t argc, char const** argv, size_t cmd_lvl,
                    struct shell_static_entry const* help_entry) {
    int ret_val = 0;
    size_t cmd_argc = (argc - cmd_lvl);
    char** cmd_argv = (char**)&argv[cmd_lvl];
    struct shell_ctx* ctx = sh->ctx;

    if (ctx->active_cmd.handler == NULL) {
        if ((help_entry != NULL) && IS_ENABLED(CONFIG_SHELL_HELP)) {
            if (help_entry->help == NULL) {
                return (-ENOEXEC);
            }

            if (help_entry->help != ctx->active_cmd.help) {
                ctx->active_cmd = *help_entry;
            }

            shell_internal_help_print(sh);
            return (SHELL_CMD_HELP_PRINTED);
        }
        else {
            if (IS_ENABLED(CONFIG_SHELL_MSG_SPECIFY_SUBCOMMAND)) {
                z_shell_fprintf(sh, SHELL_ERROR,
                                SHELL_MSG_SPECIFY_SUBCOMMAND);
            }

            return (-ENOEXEC);
        }
    }

    if (ctx->active_cmd.args.mandatory) {
        uint32_t mand = ctx->active_cmd.args.mandatory;
        uint8_t  opt8 = ctx->active_cmd.args.optional;
        uint32_t opt  = (opt8 == SHELL_OPT_ARG_CHECK_SKIP) ?
                        UINT16_MAX : opt8;
        bool const in_range = IN_RANGE(cmd_argc, mand, mand + opt);

        /* Check if argc is within allowed range */
        ret_val = cmd_precheck(sh, in_range);
    }

    if (ret_val == 0) {
        #if CONFIG_SHELL_GETOPT
        sys_getopt_init();
        #endif

        z_flag_cmd_ctx_set(sh, true);
        /* Unlock thread mutex in case command would like to borrow
         * shell context to other thread to avoid mutex deadlock.
         */
        z_shell_unlock(sh);
        if (IS_ENABLED(CONFIG_SHELL_REMOTE) &&
            (ctx->active_cmd.args.remote_cmd &
             (SHELL_CMD_FLAG_REMOTE_ROOT | SHELL_CMD_FLAG_REMOTE_SUBCMD))) {
            ret_val = z_shell_remote_cmd_exec(sh, &ctx->active_cmd,
                                              argc, argv, cmd_lvl);
            if (ret_val < 0) {
                z_shell_fprintf(sh, SHELL_ERROR,
                                "Failed to execute remote command: %d\n", ret_val);
            }
        }
        else {
            ret_val = ctx->active_cmd.handler(sh, cmd_argc, cmd_argv);
        }
        /* Bring back mutex to shell thread. */
        z_shell_lock(sh);
        z_flag_cmd_ctx_set(sh, false);
    }

    return (ret_val);
}

static void active_cmd_prepare(const struct shell_static_entry* entry,
                               struct shell_static_entry* active_cmd,
                               struct shell_static_entry* help_entry,
                               size_t* lvl, size_t* handler_lvl,
                               size_t* args_left) {
    if (entry->handler) {
        *handler_lvl = *lvl;
        *active_cmd  = *entry;
        /* If command is final handler and it has a raw optional argument,
         * then set remaining arguments to mandatory - 1 so after processing mandatory
         * args, handler is passed remaining raw string
         */
        if ((entry->subcmd == NULL) &&
            (entry->args.optional == SHELL_OPT_ARG_RAW)) {
            *args_left = entry->args.mandatory - 1;
        }
    }

    if (entry->help) {
        *help_entry = *entry;
    }
}

static bool wildcard_check_report(struct shell const* sh, bool found,
                                  const struct shell_static_entry* entry) {
    /* An error occurred, fnmatch  argument cannot be followed by argument
     * with a handler to avoid multiple function calls.
     */
    if (IS_ENABLED(CONFIG_SHELL_WILDCARD) && found && entry->handler) {
        z_shell_op_cursor_end_move(sh);
        z_shell_op_cond_next_line(sh);

        z_shell_fprintf(sh, SHELL_ERROR,
                        "Error: requested multiple function executions\n");
        return (false);
    }

    return (true);
}

/* Function is analyzing the command buffer to find matching commands. Next, it
 * invokes the  last recognized command which has a handler and passes the rest
 * of command buffer as arguments.
 *
 * By default command buffer is parsed and spaces are treated by arguments
 * separators. Complex arguments are provided in quotation marks with quotation
 * marks escaped within the argument. Argument parser is removing quotation
 * marks at argument boundary as well as escape characters within the argument.
 * However, it is possible to indicate that command shall treat remaining part
 * of command buffer as the last argument without parsing. This can be used for
 * commands which expects whole command buffer to be passed directly to
 * the command handler without any preprocessing.
 * Because of that feature, command buffer is processed argument by argument and
 * decision on further processing is based on currently processed command.
 */
static int execute(struct shell const* sh) {
    struct shell_static_entry dloc = {0};   /* Memory for dynamic commands. */
    char const* argv[CONFIG_SHELL_ARGC_MAX + 1] = {0}; /* +1 reserved for NULL */
    const struct shell_static_entry* parent = selected_cmd_get(sh);
    const struct shell_static_entry* entry  = NULL;
    struct shell_static_entry help_entry = {.help = NULL};
    size_t cmd_lvl = 0;
    size_t cmd_with_handler_lvl = 0;
    bool   wildcard_found = false;
    size_t argc = 0;
    size_t args_left = SIZE_MAX;
    char quote;
    char const** argvp;
    struct shell_ctx* ctx = sh->ctx;
    char* cmd_buf = ctx->cmd_buff;
    bool  has_last_handler = false;

    z_shell_op_cursor_end_move(sh);
    if (!z_shell_cursor_in_empty_line(sh)) {
        z_cursor_next_line_move(sh);
    }

    memset(&ctx->active_cmd, 0, sizeof(ctx->active_cmd));

    if (IS_ENABLED(CONFIG_SHELL_HISTORY)) {
        z_shell_cmd_trim(sh);
        history_put(sh, (uint8_t*)ctx->cmd_buff, ctx->cmd_buff_len);
    }

    if (IS_ENABLED(CONFIG_SHELL_WILDCARD)) {
        z_shell_wildcard_prepare(sh);
    }

    if (IS_ENABLED(CONFIG_SHELL_ALIASES)) {
        char root_cmd[CONFIG_SHELL_CMD_BUFF_SIZE];
        int ret;

        if (alias_collision_exists(parent, cmd_buf, root_cmd,
                                   sizeof(root_cmd))) {
            z_shell_fprintf(sh, SHELL_WARNING,
                            "Alias '%s' ignored because command "
                            "exists in current context\n",
                            root_cmd);
        }
        else {
            ret = z_shell_expand_alias(cmd_buf,
                                       CONFIG_SHELL_CMD_BUFF_SIZE);
            if (ret == -E2BIG) {
                z_shell_fprintf(sh, SHELL_ERROR,
                                "Alias expansion too long\n");
            }
        }
    }

    /* Parent present means we are in select mode. */
    if (parent != NULL) {
        argv[0] = parent->syntax;
        argv[1] = cmd_buf;
        argvp   = &argv[1];
        active_cmd_prepare(parent, &ctx->active_cmd, &help_entry,
                           &cmd_lvl, &cmd_with_handler_lvl, &args_left);
        cmd_lvl++;
    }
    else {
        argvp = &argv[0];
    }

    /* Below loop is analyzing subcommands of found root command. */
    while ((argc != 1) && (cmd_lvl < CONFIG_SHELL_ARGC_MAX)
           && (args_left > 0)) {
        quote   = z_shell_make_argv(&argc, argvp, cmd_buf, 2);
        cmd_buf = (char*)argvp[1];

        if (argc == 0) {
            return (-ENOEXEC);
        }
        else if ((argc == 1) && (quote != 0)) {
            z_shell_fprintf(sh, SHELL_ERROR,
                            "not terminated: %c\n", quote);
            return (-ENOEXEC);
        }

        if (IS_ENABLED(CONFIG_SHELL_HELP) && (cmd_lvl > 0) &&
            z_shell_help_request(argvp[0])) {
            /* Command called with help option so it makes no sense
             * to search deeper commands.
             */
            if (help_entry.help) {
                ctx->active_cmd = help_entry;
                shell_internal_help_print(sh);
                return (SHELL_CMD_HELP_PRINTED);
            }

            if (IS_ENABLED(CONFIG_SHELL_MSG_SPECIFY_SUBCOMMAND)) {
                z_shell_fprintf(sh, SHELL_ERROR,
                                SHELL_MSG_SPECIFY_SUBCOMMAND);
            }

            return (-ENOEXEC);
        }

        if (IS_ENABLED(CONFIG_SHELL_WILDCARD) && (cmd_lvl > 0)) {
            enum shell_wildcard_status status;

            status = z_shell_wildcard_process(sh, entry,
                                              argvp[0]);
            /* An argument without a wildcard character, or with a
             * pattern that matches no command, is processed as a
             * normal argument and reaches the handler as typed.
             */
            if ((status != SHELL_WILDCARD_NOT_FOUND) &&
                (status != SHELL_WILDCARD_CMD_NO_MATCH_FOUND)) {
                ++cmd_lvl;
                wildcard_found = true;
                continue;
            }
        }

        if (has_last_handler == false) {
            entry = z_shell_find_cmd(parent, argvp[0], &dloc);
        }

        argvp++;
        args_left--;
        if (entry) {
            if (wildcard_check_report(sh, wildcard_found, entry)
                == false) {
                return (-ENOEXEC);
            }

            active_cmd_prepare(entry, &ctx->active_cmd,
                               &help_entry, &cmd_lvl,
                               &cmd_with_handler_lvl, &args_left);
            parent = entry;
        }
        else {
            if (IS_ENABLED(CONFIG_SHELL_MSG_CMD_NOT_FOUND) &&
                (cmd_lvl == 0) &&
                (!z_shell_in_select_mode(sh) ||
                (ctx->selected_cmd->handler == NULL))) {
                z_shell_fprintf(sh, SHELL_ERROR,
                                "%s%s\n", argv[0],
                                SHELL_MSG_CMD_NOT_FOUND);
            }

            /* Unknown subcommand and no handler to pass it to as
             * an argument.
             */
            if ((cmd_lvl > 0) && (has_last_handler == false) &&
                (ctx->active_cmd.handler == NULL)) {
                if (IS_ENABLED(CONFIG_SHELL_MSG_CMD_NOT_FOUND)) {
                    z_shell_fprintf(sh, SHELL_ERROR,
                                    "%s%s\n", argvp[-1],
                                    SHELL_MSG_CMD_NOT_FOUND);
                }

                if (IS_ENABLED(CONFIG_SHELL_HELP) && (help_entry.help != NULL)) {
                    ctx->active_cmd = help_entry;
                    shell_internal_help_print(sh);
                }

                return (-ENOEXEC);
            }

            /* last handler found - no need to search commands in
             * the next iteration.
             */
            has_last_handler = true;
        }

        if (args_left || (argc == 2)) {
            cmd_lvl++;
        }
    }

    if ((cmd_lvl >= CONFIG_SHELL_ARGC_MAX) && (argc == 2)) {
        /* argc == 2 indicates that when command string was parsed
         * there was more characters remaining. It means that number of
         * arguments exceeds the limit.
         */
        z_shell_fprintf(sh, SHELL_ERROR, "%s\n",
                        SHELL_MSG_TOO_MANY_ARGS);
        return (-ENOEXEC);
    }

    if (IS_ENABLED(CONFIG_SHELL_WILDCARD) && wildcard_found) {
        z_shell_wildcard_finalize(sh);
        /* cmd_buffer has been overwritten by function finalize function
         * with all expanded commands. Hence shell_make_argv needs to
         * be called again.
         */
        (void) z_shell_make_argv(&cmd_lvl,
                                 &argv[selected_cmd_get(sh) ? 1 : 0],
                                 ctx->cmd_buff,
                                 CONFIG_SHELL_ARGC_MAX);

        if (selected_cmd_get(sh)) {
            /* Apart from what is in the command buffer, there is
             * a selected command.
             */
            cmd_lvl++;
        }
    }

    /* If a command was found */
    if (parent != NULL) {
        /* If the found command uses a raw optional argument and
         * we have a remaining unprocessed non-null string,
         * then increment command level so handler receives raw string
         */
        if ((parent->args.optional == SHELL_OPT_ARG_RAW) &&
            (argv[cmd_lvl] != NULL)) {
            cmd_lvl++;
        }
    }

    /* Executing the deepest found handler. */
    return exec_cmd(sh, cmd_lvl, argv, cmd_with_handler_lvl, &help_entry);
}

static void toggle_logs_output(struct shell const* sh) {
    const struct shell_log_backend *backend = sh->log_backend;

    if (!IS_ENABLED(CONFIG_SHELL_LOG_BACKEND)) {
        return;
    }

    if (backend->control_block->state == SHELL_LOG_BACKEND_ENABLED) {
        z_shell_log_backend_disable(backend);
    }
    else if (backend->control_block->state == SHELL_LOG_BACKEND_DISABLED) {
        z_shell_log_backend_enable(backend, (void *)sh, sh->ctx->log_level);
    }
}

static void tab_handle(struct shell const* sh) {
    char const* __argv[CONFIG_SHELL_ARGC_MAX + 1];
    /* d_entry - placeholder for dynamic command */
    struct shell_static_entry d_entry;
    const struct shell_static_entry* cmd;
    struct shell_ctx* ctx = sh->ctx;
    char const** argv = __argv;
    char const* first_match = NULL;
    size_t first = 0;
    size_t arg_idx;
    size_t longest;
    size_t argc;
    size_t cnt;
    bool alias_completion;

    /* Disable tab handling when readline is active */
    if (ctx->readline_state != SHELL_READLINE_INACTIVE) {
        return;
    }

    bool tab_possible = tab_prepare(sh, &cmd, &argv, &argc, &arg_idx,
                                    &alias_completion, &d_entry);

    if (tab_possible == false) {
        return;
    }

    if (alias_completion && (arg_idx == Z_SHELL_CMD_ROOT_LVL)) {
        find_root_completion_candidates(cmd, argv[arg_idx], &first_match,
                                        &cnt, &longest);

        if (cnt == 1U) {
            root_autocomplete(sh, argv[arg_idx], first_match);
        }
        else if (cnt > 1U) {
            root_tab_options_print(sh, cmd, argv[arg_idx], longest);
            root_partial_autocomplete(sh, cmd, argv[arg_idx]);
        }
    }
    else {
        find_completion_candidates(sh, cmd, argv[arg_idx], &first, &cnt,
                                   &longest);

        if (cnt == 1U) {
            /* Autocompletion.*/
            autocomplete(sh, cmd, argv[arg_idx], first);
        }
        else if (cnt > 1U) {
            tab_options_print(sh, cmd, argv[arg_idx], first, cnt,
                              longest);
            partial_autocomplete(sh, cmd, argv[arg_idx], first,
                                 cnt);
        }
    }
}

static void alt_metakeys_handle(struct shell const* sh, char data) {
    struct shell_ctx* ctx = sh->ctx;

    /* Optional feature */
    if (!IS_ENABLED(CONFIG_SHELL_METAKEYS)) {
        return;
    }

    if (data == SHELL_VT100_ASCII_ALT_B) {
        z_shell_op_cursor_word_move(sh, -1);
    }
    else if (data == SHELL_VT100_ASCII_ALT_F) {
        z_shell_op_cursor_word_move(sh, 1);
    }
    else if ((data == SHELL_VT100_ASCII_ALT_R) &&
             IS_ENABLED(CONFIG_SHELL_CMDS_SELECT)) {
        if (selected_cmd_get(sh) != NULL) {
            z_shell_cmd_line_erase(sh);
            z_shell_fprintf(sh, SHELL_WARNING,
                            "Restored default root commands\n");
            if (CONFIG_SHELL_CMD_ROOT[0]) {
                ctx->selected_cmd = root_cmd_find(CONFIG_SHELL_CMD_ROOT);
            }
            else {
                ctx->selected_cmd = NULL;
            }
            z_shell_print_prompt_and_cmd(sh);
        }
    }
}

static void ctrl_metakeys_handle(struct shell const* sh, char data) {
    struct shell_ctx* ctx = sh->ctx;

    /* Optional feature */
    if (!IS_ENABLED(CONFIG_SHELL_METAKEYS)) {
        return;
    }

    switch (data) {
        case SHELL_VT100_ASCII_CTRL_A : /* CTRL + A */
            z_shell_op_cursor_home_move(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_B : /* CTRL + B */
            z_shell_op_left_arrow(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_C : /* CTRL + C */
            z_shell_op_cursor_end_move(sh);
            if (!z_shell_cursor_in_empty_line(sh)) {
                z_cursor_next_line_move(sh);
            }
            z_flag_history_exit_set(sh, true);

            if (ctx->readline_state == SHELL_READLINE_ACTIVE) {
                ctx->readline_state = SHELL_READLINE_CANCELED;
            }
            else {
                cond_print_prompt(sh);
            }
            break;

        case SHELL_VT100_ASCII_CTRL_D : /* CTRL + D */
            z_shell_op_char_delete(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_E : /* CTRL + E */
            z_shell_op_cursor_end_move(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_F : /* CTRL + F */
            z_shell_op_right_arrow(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_K : /* CTRL + K */
            z_shell_op_delete_from_cursor(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_L : /* CTRL + L */
            Z_SHELL_VT100_CMD(sh, SHELL_VT100_CURSORHOME);
            Z_SHELL_VT100_CMD(sh, SHELL_VT100_CLEARSCREEN);
            z_shell_print_prompt_and_cmd(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_N : /* CTRL + N */
            history_handle(sh, false);
            break;

        case SHELL_VT100_ASCII_CTRL_P : /* CTRL + P */
            history_handle(sh, true);
            break;

        case SHELL_VT100_ASCII_CTRL_T : /* CTRL + T */
            toggle_logs_output(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_U : /* CTRL + U */
            z_shell_op_cursor_home_move(sh);
            cmd_buffer_clear(sh);
            z_flag_history_exit_set(sh, true);
            z_clear_eos(sh);
            break;

        case SHELL_VT100_ASCII_CTRL_W : /* CTRL + W */
            z_shell_op_word_remove(sh);
            z_flag_history_exit_set(sh, true);
            break;

        default :
            break;
    }
}

/* Functions returns true if new line character shall be processed */
static bool process_nl(struct shell const* sh, uint8_t data) {
    if ((data != '\r') && (data != '\n')) {
        z_flag_last_nl_set(sh, 0);
        return (false);
    }

    if ((z_flag_last_nl_get(sh) == 0U) ||
        (data == z_flag_last_nl_get(sh))) {
        z_flag_last_nl_set(sh, data);
        return (true);
    }

    return (false);
}

#define SHELL_ASCII_MAX_CHAR (127U)

static inline int ascii_filter(char const data) {
    if (IS_ENABLED(CONFIG_SHELL_ASCII_FILTER)) {
        return (uint8_t)data > SHELL_ASCII_MAX_CHAR ? -EINVAL : 0;
    }
    else {
        return (0);
    }
}

static void state_collect(struct shell const* sh) {
    struct shell_ctx* ctx = sh->ctx;
    size_t count = 0U;
    char data;
    int ret;

    while (true) {
        shell_bypass_cb_t bypass = ctx->bypass;
        void* bypass_user_data = ctx->bypass_user_data;

        if (bypass) {
            uint8_t buf[CONFIG_SHELL_BYPASS_READ_BUF_SIZE];

            ret = sh->iface->api->read(sh->iface, buf,
                                       sizeof(buf), &count);
            if (ret < 0) {
                return;
            }

            if (count) {
                z_flag_cmd_ctx_set(sh, true);
                /** Unlock the shell mutex before calling the bypass function,
                 * allowing shell APIs (e.g. shell_print()) to be used inside it.
                 * Since these APIs require the mutex to be unlocked,
                 * we temporarily leave the shell context and transfer control
                 * to the bypass function.
                 */
                z_shell_unlock(sh);
                bypass(sh, buf, count, bypass_user_data);
                /* After returning, we're back in the shell context — re-acquire
                 * the shell mutex on the shell thread.
                 */
                z_shell_lock(sh);
                z_flag_cmd_ctx_set(sh, false);
                /* Check if bypass mode ended. */
                if (!(volatile shell_bypass_cb_t*)ctx->bypass) {
                    cond_print_prompt(sh);
                }
                else {
                    continue;
                }
            }

            return;
        }

        ret = sh->iface->api->read(sh->iface, &data,
                                   sizeof(data), &count);
        if (ret < 0) {
            return;
        }

        if (count == 0) {
            return;
        }

        if (ascii_filter(data) != 0) {
            continue;
        }

        switch (ctx->receive_state) {
            case SHELL_RECEIVE_DEFAULT :
                if (process_nl(sh, data)) {
                    /* Running in a re-entry for user input */
                    if (ctx->readline_state == SHELL_READLINE_ACTIVE) {
                        z_cursor_next_line_move(sh);
                        ctx->readline_state = SHELL_READLINE_DONE;
                        return;
                    }

                    if (!ctx->cmd_buff_len) {
                        history_mode_exit(sh);
                        z_cursor_next_line_move(sh);
                    }
                    else {
                        /* Command execution */
                        ctx->ret_val = execute(sh);
                    }

                    /* Function responsible for printing prompt
                     * on received NL.
                     */
                    cond_print_prompt(sh);
                    continue;
                }

                switch (data) {
                    case SHELL_VT100_ASCII_ESC : /* ESCAPE */
                        receive_state_change(sh, SHELL_RECEIVE_ESC);
                        break;

                    case '\0' :
                        break;

                    case '\t' : /* TAB */
                        if (z_flag_echo_get(sh) &&
                            IS_ENABLED(CONFIG_SHELL_TAB)) {
                            /* If the Tab key is pressed, "history
                             * mode" must be terminated because
                             * tab and history handlers are sharing
                             * the same array: temp_buff.
                             */
                            z_flag_history_exit_set(sh, true);
                            tab_handle(sh);
                        }
                        break;

                    case SHELL_VT100_ASCII_BSPACE : /* BACKSPACE */
                        if (z_flag_echo_get(sh)) {
                            z_flag_history_exit_set(sh, true);
                            z_shell_op_char_backspace(sh);
                        }
                        break;

                    case SHELL_VT100_ASCII_DEL : /* DELETE */
                        if (z_flag_echo_get(sh)) {
                            z_flag_history_exit_set(sh, true);
                            if (z_flag_mode_delete_get(sh)) {
                                z_shell_op_char_backspace(sh);
                            }
                            else {
                                z_shell_op_char_delete(sh);
                            }
                        }
                        break;

                    default :
                        if (isprint((int)data) != 0) {
                            z_flag_history_exit_set(sh, true);
                            z_shell_op_char_insert(sh, data);
                        }
                        else if (z_flag_echo_get(sh)) {
                            ctrl_metakeys_handle(sh, data);
                        }
                        break;
                }
                break;

            case SHELL_RECEIVE_ESC :
                if (data == '[') {
                    receive_state_change(sh,
                                         SHELL_RECEIVE_ESC_SEQ);
                    break;
                }
                else if (z_flag_echo_get(sh)) {
                    alt_metakeys_handle(sh, data);
                }
                receive_state_change(sh, SHELL_RECEIVE_DEFAULT);
                break;

            case SHELL_RECEIVE_ESC_SEQ :
                receive_state_change(sh, SHELL_RECEIVE_DEFAULT);

                if (!z_flag_echo_get(sh)) {
                    continue;
                }

                switch (data) {
                    case 'A' : /* UP arrow */
                        history_handle(sh, true);
                        break;

                    case 'B' : /* DOWN arrow */
                        history_handle(sh, false);
                        break;

                    case 'C' : /* RIGHT arrow */
                        z_shell_op_right_arrow(sh);
                        break;

                    case 'D' : /* LEFT arrow */
                        z_shell_op_left_arrow(sh);
                        break;

                    case '4' : /* END Button in ESC[n~ mode */
                        receive_state_change(sh,
                                             SHELL_RECEIVE_TILDE_EXP);
                        __fallthrough;
                    case 'F' : /* END Button in VT100 mode */
                        z_shell_op_cursor_end_move(sh);
                        break;

                    case '1' : /* HOME Button in ESC[n~ mode */
                        receive_state_change(sh,
                                             SHELL_RECEIVE_TILDE_EXP);
                        __fallthrough;
                    case 'H' : /* HOME Button in VT100 mode */
                        z_shell_op_cursor_home_move(sh);
                        break;

                    case '2' : /* INSERT Button in ESC[n~ mode */
                        receive_state_change(sh,
                                             SHELL_RECEIVE_TILDE_EXP);
                        __fallthrough;
                    case 'L' : { /* INSERT Button in VT100 mode */
                        bool status = z_flag_insert_mode_get(sh);

                        z_flag_insert_mode_set(sh, !status);
                        break;
                    }

                    case '3' : /* DELETE Button in ESC[n~ mode */
                        receive_state_change(sh,
                                             SHELL_RECEIVE_TILDE_EXP);
                        if (z_flag_echo_get(sh)) {
                            z_shell_op_char_delete(sh);
                        }
                        break;

                    default :
                        break;
                }
                break;

            case SHELL_RECEIVE_TILDE_EXP :
                receive_state_change(sh, SHELL_RECEIVE_DEFAULT);
                break;

            default :
                receive_state_change(sh, SHELL_RECEIVE_DEFAULT);
                break;
        }

        z_transport_buffer_flush(sh);
    }
}

static void transport_evt_handler(enum shell_transport_evt evt_type, void* ctx) {
    struct shell* sh = (struct shell*)ctx;
    enum shell_signal sig = (evt_type == SHELL_TRANSPORT_EVT_RX_RDY)
                            ? SHELL_SIGNAL_RXRDY
                            : SHELL_SIGNAL_TXDONE;

    k_event_post(&sh->ctx->signal_event, sig);
}

static void shell_log_process(struct shell const* sh) {
    struct shell_ctx* ctx = sh->ctx;
    bool processed = false;
    bool prompt_drawn = false;
    bool readline_active = (ctx->readline_state == SHELL_READLINE_ACTIVE);

    if (!ctx->bypass &&
        !IS_ENABLED(CONFIG_LOG_MODE_IMMEDIATE) &&
        !readline_active) {
        z_shell_cmd_line_erase(sh);
    }

    do {
        if (!IS_ENABLED(CONFIG_LOG_MODE_IMMEDIATE)) {
            if (readline_active) {
                z_cursor_restore(sh);
                z_clear_eos(sh);
            }
            else if (!ctx->bypass && prompt_drawn) {
                z_shell_cmd_line_erase(sh);
                prompt_drawn = false;
            }

            processed = z_shell_log_backend_process(
                            sh->log_backend);
        }

        if (readline_active) {
            z_cursor_save(sh);

            if (ctx->readline_prompt != NULL) {
                z_shell_fprintf(sh, SHELL_NORMAL, "%s",
                                ctx->readline_prompt);
            }
            z_shell_print_cmd(sh);
            z_shell_op_cursor_position_synchronize(sh);
        }
        else if (!ctx->bypass &&
                 processed &&
                 (ctx->cmd_buff_len > 0)) {
            /* User is typing: reprint the prompt after each log
             * message and give the input a chance to arrive.
             */
            z_shell_print_prompt_and_cmd(sh);
            prompt_drawn = true;
            k_msleep(15);
        }

    } while (processed && !k_event_test(&ctx->signal_event, SHELL_SIGNAL_RXRDY));

    /* Redraw the prompt once after a log batch is fully drained. */
    if (!ctx->bypass && !readline_active && !prompt_drawn) {
        z_shell_print_prompt_and_cmd(sh);
    }
}

static int instance_init(struct shell const* sh,
                         void const* transport_config,
                         struct shell_backend_config_flags cfg_flags) {
    __ASSERT_NO_MSG((sh->shell_flag == SHELL_FLAG_CRLF_DEFAULT) ||
                    (sh->shell_flag == SHELL_FLAG_OLF_CRLF));
    struct shell_ctx* ctx = sh->ctx;

    memset(ctx, 0, sizeof(*ctx));
    if (CONFIG_SHELL_CMD_ROOT[0]) {
        ctx->selected_cmd = root_cmd_find(CONFIG_SHELL_CMD_ROOT);
    }

    k_event_init(&ctx->signal_event);
    k_mutex_init(&ctx->lock_mtx);

    if (IS_ENABLED(CONFIG_SHELL_STATS)) {
        sh->stats->log_lost_cnt = 0;
    }

    z_flag_tx_rdy_set(sh, true);

    ctx->vt100_ctx.cons.terminal_wid = CONFIG_SHELL_DEFAULT_TERMINAL_WIDTH;
    ctx->vt100_ctx.cons.terminal_hei = CONFIG_SHELL_DEFAULT_TERMINAL_HEIGHT;

    #if IS_ENABLED(CONFIG_SHELL_PROMPT_CHANGE)
    shell_prompt_change(sh, sh->default_prompt);
    #else
    ctx->prompt = sh->default_prompt;
    ctx->vt100_ctx.cons.name_len = z_shell_strlen(ctx->prompt);
    #endif

    /* Configure backend according to enabled shell features and backend
     * specific settings.
     */
    cfg_flags.obscure     &= IS_ENABLED(CONFIG_SHELL_START_OBSCURED);
    cfg_flags.use_colors  &= IS_ENABLED(CONFIG_SHELL_VT100_COLORS);
    cfg_flags.use_vt100   &= IS_ENABLED(CONFIG_SHELL_VT100_COMMANDS);
    cfg_flags.echo        &= IS_ENABLED(CONFIG_SHELL_ECHO_STATUS);
    cfg_flags.mode_delete &= IS_ENABLED(CONFIG_SHELL_BACKSPACE_MODE_DELETE);
    ctx->cfg.flags = cfg_flags;

    int ret = sh->iface->api->init(sh->iface, transport_config,
                                   transport_evt_handler,
                                   (void*)sh);
    if (ret == 0) {
        state_set(sh, SHELL_STATE_INITIALIZED);
    }

    return (ret);
}

static int instance_uninit(struct shell const* sh) {
    __ASSERT_NO_MSG(sh);
    __ASSERT_NO_MSG(sh->ctx && sh->iface);

    int err;

    if (z_flag_processing_get(sh)) {
        return (-EBUSY);
    }

    if (IS_ENABLED(CONFIG_SHELL_LOG_BACKEND)) {
        /* todo purge log queue */
        z_shell_log_backend_disable(sh->log_backend);
    }

    err = sh->iface->api->uninit(sh->iface);
    if (err != 0) {
        return (err);
    }

    history_purge(sh);
    state_set(sh, SHELL_STATE_UNINITIALIZED);

    return (0);
}

typedef void (*shell_signal_handler_t)(struct shell const* sh);

static void shell_signal_handle(struct shell const* sh,
                                enum shell_signal sig,
                                shell_signal_handler_t handler) {
    if (!k_event_test(&sh->ctx->signal_event, sig)) {
        return;
    }

    k_event_clear(&sh->ctx->signal_event, sig);
    handler(sh);
}

static void kill_handler(struct shell const* sh) {
    int err = instance_uninit(sh);

    if (sh->ctx->uninit_cb) {
        sh->ctx->uninit_cb(sh, err);
    }

    sh->ctx->tid = NULL;
    k_thread_abort(k_current_get());

    CODE_UNREACHABLE;
}

void shell_thread(void* shell_handle, void* p2, void* p3) {
    struct shell* sh = shell_handle;
    struct shell_ctx* ctx = sh->ctx;
    const struct shell_transport_api* api = sh->iface->api;
    int err;

    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    if (IS_ENABLED(CONFIG_SHELL_AUTOSTART)) {
        /* Enable shell and print prompt. */
        err = shell_start(sh);
        if (err != 0) {
            return;
        }
    }

    while (true) {
        k_event_wait(&ctx->signal_event,
                     (SHELL_SIGNAL_RXRDY | SHELL_SIGNAL_LOG_MSG | SHELL_SIGNAL_KILL),
                     false,
                     K_FOREVER);

        z_shell_lock(sh);

        shell_signal_handle(sh, SHELL_SIGNAL_KILL, kill_handler);
        shell_signal_handle(sh, SHELL_SIGNAL_RXRDY, shell_process);
        if (IS_ENABLED(CONFIG_SHELL_LOG_BACKEND)) {
            shell_signal_handle(sh, SHELL_SIGNAL_LOG_MSG,
                                shell_log_process);
        }

        if (api->update) {
            api->update(sh->iface);
        }

        z_shell_unlock(sh);
    }
}

int shell_init(struct shell const* sh, void const* transport_config,
               struct shell_backend_config_flags cfg_flags,
               bool log_backend, uint32_t init_log_level) {
    __ASSERT_NO_MSG(sh);
    __ASSERT_NO_MSG(sh->ctx && sh->iface && sh->default_prompt);

    if (sh->ctx->tid) {
        return (-EALREADY);
    }

    int err = instance_init(sh, transport_config, cfg_flags);

    if (err != 0) {
        return (err);
    }

    z_flag_handle_log_set(sh, log_backend);
    sh->ctx->log_level = init_log_level;

    err = sh->iface->api->enable(sh->iface, false);
    if (err != 0) {
        instance_uninit(sh);
        return (err);
    }

    k_tid_t tid = k_thread_create(sh->thread,
                                  sh->stack, CONFIG_SHELL_STACK_SIZE,
                                  shell_thread, (void*)sh, NULL, NULL,
                                  SHELL_THREAD_PRIORITY, 0, K_NO_WAIT);

    sh->ctx->tid = tid;
    k_thread_name_set(tid, sh->name);

    return (0);
}

void shell_uninit(struct shell const* sh, shell_uninit_cb_t cb) {
    __ASSERT_NO_MSG(sh);

    if (IS_ENABLED(CONFIG_MULTITHREADING)) {
        sh->ctx->uninit_cb = cb;
        k_event_post(&sh->ctx->signal_event, SHELL_SIGNAL_KILL);
        return;
    }

    int err = instance_uninit(sh);

    if (cb) {
        cb(sh, err);
    }
    else {
        __ASSERT_NO_MSG(0);
    }
}

int shell_start(struct shell const* sh) {
    __ASSERT_NO_MSG(sh);
    __ASSERT_NO_MSG(sh->ctx && sh->iface && sh->default_prompt);

    if (state_get(sh) != SHELL_STATE_INITIALIZED) {
        return (-ENOTSUP);
    }

    if (IS_ENABLED(CONFIG_SHELL_LOG_BACKEND) && z_flag_handle_log_get(sh)
        && !z_flag_obscure_get(sh)) {
        z_shell_log_backend_enable(sh->log_backend, (void*)sh, sh->ctx->log_level);
    }

    if (!z_shell_trylock(sh, SHELL_TX_MTX_TIMEOUT)) {
        return (-EBUSY);
    }

    if (IS_ENABLED(CONFIG_SHELL_VT100_COLORS)) {
        z_shell_vt100_color_set(sh, SHELL_NORMAL);
    }

    /*
     * If the shell is stopped with the shell_stop function, its backend remains active
     * and continues to buffer incoming data. As a result, when the shell is resumed,
     * all buffered data is processed, which may lead to the execution of commands
     * received while the shell was stopped.
     */
    z_shell_backend_rx_buffer_flush(sh);

    /* print new line before printing the prompt to clear the line
     * vt100 are not used here for compatibility reasons
     */
    z_cursor_next_line_move(sh);
    state_set(sh, SHELL_STATE_ACTIVE);

    /* Print prompt. */
    cond_print_prompt(sh);

    z_shell_unlock(sh);

    return (0);
}

int shell_stop(struct shell const* sh) {
    __ASSERT_NO_MSG(sh);
    __ASSERT_NO_MSG(sh->ctx);

    enum shell_state state = state_get(sh);

    if ((state == SHELL_STATE_INITIALIZED) ||
        (state == SHELL_STATE_UNINITIALIZED)) {
        return (-ENOTSUP);
    }

    /*
     * This is the same lock shell_thread() holds for as long as it's
     * busy in shell_process()/state_collect(). If we don't grab it here
     * too, we can race with a command that's still running on the shell
     * thread: it ends with an unconditional state_set(ACTIVE), which
     * stomps on the SHELL_STATE_INITIALIZED we're setting below and the
     * log backend is left disabled for good (shell_start() won't touch
     * it since the state looks wrong).
     */
    if (!z_shell_trylock(sh, SHELL_TX_MTX_TIMEOUT)) {
        return (-EBUSY);
    }

    state_set(sh, SHELL_STATE_INITIALIZED);

    if (IS_ENABLED(CONFIG_SHELL_LOG_BACKEND)) {
        z_shell_log_backend_disable(sh->log_backend);
    }

    z_shell_unlock(sh);

    return (0);
}

void shell_process(struct shell const* sh) {
    __ASSERT_NO_MSG(sh);
    __ASSERT_NO_MSG(sh->ctx);

    /* atomically set the processing flag */
    z_flag_processing_set(sh, true);

    switch (sh->ctx->state) {
        case SHELL_STATE_UNINITIALIZED :
        case SHELL_STATE_INITIALIZED :
            /* Console initialized but not started. */
            break;

        case SHELL_STATE_ACTIVE :
            state_collect(sh);
            break;

        default :
            break;
    }

    /* atomically clear the processing flag */
    z_flag_processing_set(sh, false);
}

struct shell const* shell_backend_get_by_name(char const* backend_name) {
    STRUCT_SECTION_FOREACH(shell, backend) {
        if (strcmp(backend_name, backend->name) == 0) {
            return (backend);
        }
    }

    return (NULL);
}

static void z_shell_print(struct shell const* sh, enum shell_vt100_color color, bool do_cbprintf,
                          void* ptr, va_list args) {
    __ASSERT_NO_MSG(sh);
    __ASSERT(!k_is_in_isr(), "Thread context required.");

    /* This path may block (k_event_wait) when the TX buffer is full.
     * Bail out if we cannot yield to avoid a deadlock in contexts
     * such as ISRs, spinlocks, or pre-kernel.
     */
    if (!k_can_yield()) {
        return;
    }

    __ASSERT_NO_MSG(sh->ctx);
    __ASSERT_NO_MSG(z_flag_cmd_ctx_get(sh) ||
                    (k_current_get() != sh->ctx->tid));
    __ASSERT_NO_MSG(sh->fprintf_ctx);

    struct shell_ctx* ctx = sh->ctx;

    /* Sending a message to a non-active shell leads to a dead lock. */
    if (state_get(sh) != SHELL_STATE_ACTIVE) {
        z_flag_print_noinit_set(sh, true);
        return;
    }

    if (!z_shell_trylock(sh, SHELL_TX_MTX_TIMEOUT)) {
        return;
    }

    if (!z_flag_cmd_ctx_get(sh) && !ctx->bypass && z_flag_use_vt100_get(sh)) {
        z_shell_cmd_line_erase(sh);
    }

    if (do_cbprintf) {
        z_shell_cbpprintf(sh, color, ptr);
    }
    else {
        z_shell_vfprintf(sh, color, ptr, args);
    }

    if (!z_flag_cmd_ctx_get(sh) && !ctx->bypass && z_flag_use_vt100_get(sh)) {
        z_shell_print_prompt_and_cmd(sh);
    }

    z_transport_buffer_flush(sh);
    z_shell_unlock(sh);
}

void shell_cbpprintf(struct shell const* sh, enum shell_vt100_color color, void* package) {
    va_list no_used = {0};

    z_shell_print(sh, color, true, package, no_used);
}

/* This function mustn't be used from shell context to avoid deadlock.
 * It also must not be called with interrupts locked (e.g. inside a
 * K_SPINLOCK block) or from ISR context, as the implementation may
 * block on kernel primitives that require a context switch.
 * However it can be used in shell command handlers.
 */
void shell_vfprintf(struct shell const* sh, enum shell_vt100_color color, char const* fmt,
                    va_list args) {
    z_shell_print(sh, color, false, (void*)fmt, args);
}

void shell_fprintf_impl(struct shell const* sh, enum shell_vt100_color color, char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    z_shell_print(sh, color, false, (void*)fmt, args);
    va_end(args);
}

#if defined(_MSC_VER) /* #CUSTOM@NDRS */
void shell_fprintf_info(struct shell const* sh, char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    z_shell_print(sh, SHELL_INFO, false, (void*)fmt, args);
    va_end(args);
}

void shell_fprintf_normal(struct shell const* sh, char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    z_shell_print(sh, SHELL_NORMAL, false, (void*)fmt, args);
    va_end(args);
}

void shell_fprintf_warn(struct shell const* sh, char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    z_shell_print(sh, SHELL_WARNING, false, (void*)fmt, args);
    va_end(args);
}

void shell_fprintf_error(struct shell const* sh, char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    z_shell_print(sh, SHELL_ERROR, false, (void*)fmt, args);
    va_end(args);
}
#endif /* _MSC_VER */

/* Wall print to one instance. Unlike z_shell_print(), an instance that is not
 * active or is in bypass mode is skipped without setting the print_noinit flag,
 * and the input line is cleared and redrawn as for log output.
 */
static void wall_vfprintf(struct shell const* sh, enum shell_vt100_color color, char const* fmt,
                          va_list args) {
    bool readline_active;

    __ASSERT_NO_MSG(z_flag_cmd_ctx_get(sh) || (k_current_get() != sh->ctx->tid));

    /* Checked before locking as in z_shell_print(): sending a message to a
     * non-active shell leads to a dead lock.
     */
    if (state_get(sh) != SHELL_STATE_ACTIVE) {
        return;
    }

    if (!z_shell_trylock(sh, SHELL_TX_MTX_TIMEOUT)) {
        return;
    }

    if ((state_get(sh) == SHELL_STATE_ACTIVE) && (sh->ctx->bypass == NULL)) {
        readline_active = (sh->ctx->readline_state == SHELL_READLINE_ACTIVE);

        z_shell_input_line_clear(sh, readline_active);
        z_shell_vfprintf(sh, color, fmt, args);
        z_shell_input_line_redraw(sh, readline_active);
        z_transport_buffer_flush(sh);
    }

    z_shell_unlock(sh);
}

void shell_wall_vfprintf(enum shell_vt100_color color, char const* fmt, va_list args) {
    __ASSERT(!k_is_in_isr(), "Thread context required.");

    /* The print may block when a TX buffer is full. */
    if (!k_can_yield()) {
        return;
    }

    STRUCT_SECTION_FOREACH(shell, sh) {
        va_list args_copy;

        va_copy(args_copy, args);
        wall_vfprintf(sh, color, fmt, args_copy);
        va_end(args_copy);
    }
}

void shell_wall_fprintf(enum shell_vt100_color color, char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    shell_wall_vfprintf(color, fmt, args);
    va_end(args);
}

void shell_wall_fprintf_info(char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    shell_wall_vfprintf(SHELL_INFO, fmt, args);
    va_end(args);
}

void shell_wall_fprintf_normal(char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    shell_wall_vfprintf(SHELL_NORMAL, fmt, args);
    va_end(args);
}

void shell_wall_fprintf_warn(char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    shell_wall_vfprintf(SHELL_WARNING, fmt, args);
    va_end(args);
}

void shell_wall_fprintf_error(char const* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    shell_wall_vfprintf(SHELL_ERROR, fmt, args);
    va_end(args);
}

void shell_wall_hexdump(uint8_t const* data, size_t len) {
    char line[Z_SHELL_HEXDUMP_LINE_SIZE];
    unsigned int offset = 0U;

    while (len > 0U) {
        size_t line_len = MIN(len, SHELL_HEXDUMP_BYTES_IN_LINE);

        z_shell_hexdump_line_format(line, sizeof(line), offset, &data[offset], line_len);
        shell_wall_fprintf_normal("%s\n", line);

        len -= line_len;
        offset += line_len;
    }
}

int shell_prompt_change(struct shell const* sh, char const* prompt) {
    #if IS_ENABLED(CONFIG_SHELL_PROMPT_CHANGE)
    __ASSERT_NO_MSG(sh);

    if (prompt == NULL) {
        return (-EINVAL);
    }

    size_t prompt_length = z_shell_strlen(prompt);

    if (!z_shell_trylock(sh, SHELL_TX_MTX_TIMEOUT)) {
        return (-EBUSY);
    }

    if ((prompt_length + 1) > CONFIG_SHELL_PROMPT_BUFF_SIZE) {
        z_shell_unlock(sh);
        return (-EINVAL);
    }

    strlcpy(sh->ctx->prompt, prompt, sizeof(sh->ctx->prompt));

    sh->ctx->vt100_ctx.cons.name_len = prompt_length;

    z_shell_unlock(sh);

    return (0);
    #else
    return (-EPERM);
    #endif
}

#if defined(CONFIG_SHELL_HELP)
void shell_help(struct shell const* sh) {
    if (!z_shell_trylock(sh, SHELL_TX_MTX_TIMEOUT)) {
        return;
    }
    shell_internal_help_print(sh);
    z_shell_unlock(sh);
}
#endif

int shell_execute_cmd(struct shell const* sh, char const* cmd) {
    uint16_t cmd_len = z_shell_strlen(cmd);
    int ret_val;

    if (cmd == NULL) {
        return (-ENOEXEC);
    }

    if (cmd_len > (CONFIG_SHELL_CMD_BUFF_SIZE - 1)) {
        return (-ENOMEM);
    }

    if (sh == NULL) {
        #if defined(CONFIG_SHELL_BACKEND_DUMMY)
        sh = shell_backend_dummy_get_ptr();
        #else
        return (-EINVAL);
        #endif
    }

    __ASSERT(!z_flag_cmd_ctx_get(sh), "Function cannot be called"
                                      " from command context");
    struct shell_ctx* ctx = sh->ctx;

    strlcpy(ctx->cmd_buff, cmd, sizeof(ctx->cmd_buff));
    ctx->cmd_buff_len = cmd_len;
    ctx->cmd_buff_pos = cmd_len;

    if (!z_shell_trylock(sh, SHELL_TX_MTX_TIMEOUT)) {
        return (-ENOEXEC);
    }
    ret_val = execute(sh);
    z_shell_unlock(sh);

    cmd_buffer_clear(sh);

    return (ret_val);
}

int shell_insert_mode_set(struct shell const* sh, bool val) {
    if (sh == NULL) {
        return (-EINVAL);
    }

    return (int)z_flag_insert_mode_set(sh, val);
}

int shell_use_colors_set(struct shell const* sh, bool val) {
    if (sh == NULL) {
        return (-EINVAL);
    }

    return (int)z_flag_use_colors_set(sh, val);
}

int shell_use_vt100_set(struct shell const* sh, bool val) {
    if (sh == NULL) {
        return (-EINVAL);
    }

    return (int)z_flag_use_vt100_set(sh, val);
}

int shell_get_return_value(struct shell const* sh) {
    if (sh == NULL) {
        return (-EINVAL);
    }

    return z_shell_get_return_value(sh);
}

int shell_echo_set(struct shell const* sh, bool val) {
    if (sh == NULL) {
        return (-EINVAL);
    }

    return (int)z_flag_echo_set(sh, val);
}

int shell_obscure_set(struct shell const* sh, bool val) {
    if (sh == NULL) {
        return (-EINVAL);
    }

    return (int)z_flag_obscure_set(sh, val);
}

int shell_mode_delete_set(struct shell const* sh, bool val) {
    if (sh == NULL) {
        return (-EINVAL);
    }

    return (int)z_flag_mode_delete_set(sh, val);
}

void shell_set_bypass(struct shell const* sh, shell_bypass_cb_t bypass, void* user_data) {
    __ASSERT_NO_MSG(sh);

    sh->ctx->bypass = bypass;
    sh->ctx->bypass_user_data = user_data;

    if (bypass == NULL) {
        cmd_buffer_clear(sh);
    }
}

bool shell_ready(struct shell const* sh) {
    __ASSERT_NO_MSG(sh);

    return (state_get(sh) == SHELL_STATE_ACTIVE);
}

void shell_readline_prompt_set(struct shell const* sh, char const* prompt) {
    sh->ctx->readline_prompt = prompt;
}

int shell_readline(struct shell const* sh, uint8_t* buf, size_t len, k_timeout_t timeout) {
    k_timepoint_t end = sys_timepoint_calc(timeout);
    int ret;

    __ASSERT_NO_MSG(sh != NULL);

    /* Only allow calling from inside a shell command with no bypass active */
    if (!z_flag_cmd_ctx_get(sh) || sh->ctx->bypass != NULL) {
        return (-EACCES);
    }

    struct shell_ctx* ctx = sh->ctx;
    ctx->readline_state = SHELL_READLINE_ACTIVE;

    /* Save the current command buffer */
    ctx->cmd_tmp_buff_len = ctx->cmd_buff_len;
    ctx->cmd_tmp_buff_pos = ctx->cmd_buff_pos;
    memcpy(ctx->temp_buff, ctx->cmd_buff, ctx->cmd_buff_len);

    /* Clear the buffer for user input */
    cmd_buffer_clear(sh);

    /* Save cursor position so log output can return here, then print
     * the readline prompt.  After every log message the position is
     * re-saved so it always points to the line right after the last log.
     */
    z_cursor_save(sh);
    if (ctx->readline_prompt != NULL) {
        z_shell_fprintf(sh, SHELL_NORMAL, "%s", ctx->readline_prompt);
    }

    while (true) {
        state_collect(sh);

        /* Process deferred logs during readline */
        if (IS_ENABLED(CONFIG_SHELL_LOG_BACKEND) &&
            k_event_test(&ctx->signal_event, SHELL_SIGNAL_LOG_MSG)) {
            k_event_clear(&ctx->signal_event, SHELL_SIGNAL_LOG_MSG);
            shell_log_process(sh);
        }

        if (ctx->readline_state == SHELL_READLINE_DONE) {
            if ((buf == NULL) || (ctx->cmd_buff_len >= len)) {
                ret = -ENOBUFS;
                break;
            }

            memcpy(buf, ctx->cmd_buff, ctx->cmd_buff_len);
            buf[ctx->cmd_buff_len] = '\0';

            ret = ctx->cmd_buff_len;
            break;
        }

        if (ctx->readline_state == SHELL_READLINE_CANCELED) {
            ret = -ECANCELED;
            break;
        }

        /* Check for timeout */
        if (sys_timepoint_expired(end)) {
            ret = -ETIMEDOUT;
            break;
        }

        /* Small delay to avoid busy-waiting */
        k_msleep(1);
    }

    /* Restore the command state */
    ctx->cmd_buff_len = ctx->cmd_tmp_buff_len;
    ctx->cmd_buff_pos = ctx->cmd_tmp_buff_pos;
    memcpy(ctx->cmd_buff, ctx->temp_buff, ctx->cmd_buff_len);

    ctx->readline_prompt = NULL;
    ctx->readline_state  = SHELL_READLINE_INACTIVE;

    return (ret);
}

static int cmd_help(struct shell const* sh, size_t argc, char** argv) {
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    #if defined(CONFIG_SHELL_TAB)
    shell_print(sh, "Please press the <Tab> button to see all available "
                    "commands.");
    #endif

    #if defined(CONFIG_SHELL_TAB_AUTOCOMPLETION)
    shell_print(sh,
                "You can also use the <Tab> button to prompt or auto-complete"
                " all commands or its subcommands.");
    #endif

    #if defined(CONFIG_SHELL_HELP)
    shell_print(sh,
                "You can try to call commands with <-h> or <--help> parameter"
                " for more information.");
    #endif

    #if defined(CONFIG_SHELL_METAKEYS)
    shell_print(sh,
                "\nShell supports following meta-keys:\n"
                "  Ctrl + (a key from: abcdefklnptuw)\n"
                "  Alt  + (a key from: bf)\n"
                "Please refer to shell documentation for more details.");
    #endif

    if (IS_ENABLED(CONFIG_SHELL_HELP)) {
        /* For NULL argument function will print all root commands */
        z_shell_lock(sh);
        z_shell_help_subcmd_print(sh, NULL,
                                  "\nAvailable commands:\n");
        z_transport_buffer_flush(sh);
        z_shell_unlock(sh);
    }
    else {
        const struct shell_static_entry* entry;
        size_t idx = 0;

        shell_print(sh, "\nAvailable commands:");
        while ((entry = z_shell_cmd_get(NULL, idx++, NULL)) != NULL) {
            shell_print(sh, "  %s", entry->syntax);
        }
    }

    return (0);
}

SHELL_CMD_ARG_REGISTER(help, NULL, "Prints the help message.", cmd_help, 1, 0);
