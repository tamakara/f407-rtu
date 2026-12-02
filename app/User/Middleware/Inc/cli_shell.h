#ifndef CLI_SHELL_H
#define CLI_SHELL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CLI_LINE_MAX_LEN 96U
#define CLI_MAX_ARGS 8U

typedef int (*cli_printf_fn_t)(const char *fmt, ...);
typedef int (*cli_cmd_handler_t)(int argc, char *argv[]);

typedef struct
{
  const char *name;
  const char *help;
  cli_cmd_handler_t handler;
} cli_cmd_t;

typedef struct
{
  const cli_cmd_t *cmd_table;
  size_t cmd_count;
  cli_printf_fn_t printf_fn;
  const char *prompt;
  char line_buf[CLI_LINE_MAX_LEN];
  uint16_t line_len;
  bool last_was_cr;
} cli_shell_t;

bool cli_init(cli_shell_t *cli,
              const cli_cmd_t *cmd_table,
              size_t cmd_count,
              cli_printf_fn_t printf_fn,
              const char *prompt);
void cli_feed_byte(cli_shell_t *cli, uint8_t ch);
void cli_print_help(const cli_shell_t *cli);

#endif /* CLI_SHELL_H */
