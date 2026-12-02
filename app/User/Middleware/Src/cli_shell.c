#include "cli_shell.h"
#include <string.h>

static void cli_print_prompt(const cli_shell_t *cli)
{
  if (cli->prompt != NULL)
  {
    cli->printf_fn("%s", cli->prompt);
  }
}

static int cli_split_args(char *line, char *argv[], int max_args)
{
  int argc = 0;
  char *p = line;

  while (*p != '\0' && argc < max_args)
  {
    /* 跳过前导空格和制表符 */
    while (*p == ' ' || *p == '\t')
    {
      p++;
    }
    if (*p == '\0')
    {
      break;
    }

    argv[argc++] = p;

    /* 走到本参数末尾，原地填 '\0' 截断（零 malloc） */
    while (*p != '\0' && *p != ' ' && *p != '\t')
    {
      p++;
    }
    if (*p != '\0')
    {
      *p = '\0';
      p++;
    }
  }

  return argc;
}

static void cli_exec_line(cli_shell_t *cli)
{
  char *argv[CLI_MAX_ARGS];
  int argc = cli_split_args(cli->line_buf, argv, (int)CLI_MAX_ARGS);

  if (argc <= 0)
  {
    return;
  }

  for (size_t i = 0U; i < cli->cmd_count; i++)
  {
    if (strcmp(argv[0], cli->cmd_table[i].name) == 0)
    {
      if (cli->cmd_table[i].handler != NULL)
      {
        (void)cli->cmd_table[i].handler(argc, argv);
      }
      return;
    }
  }

  cli->printf_fn("Unknown command: '%s'. Type 'help' for list.\r\n", argv[0]);
}

bool cli_init(cli_shell_t *cli,
              const cli_cmd_t *cmd_table,
              size_t cmd_count,
              cli_printf_fn_t printf_fn,
              const char *prompt)
{
  if (cli == NULL || cmd_table == NULL || printf_fn == NULL)
  {
    return false;
  }

  cli->cmd_table = cmd_table;
  cli->cmd_count = cmd_count;
  cli->printf_fn = printf_fn;
  cli->prompt = prompt;
  cli->line_len = 0U;
  cli->last_was_cr = false;

  cli_print_prompt(cli);
  return true;
}

void cli_print_help(const cli_shell_t *cli)
{
  if (cli == NULL || cli->printf_fn == NULL)
  {
    return;
  }

  cli->printf_fn("Available commands:\r\n");
  for (size_t i = 0U; i < cli->cmd_count; i++)
  {
    cli->printf_fn("  %-10s - %s\r\n",
                   cli->cmd_table[i].name,
                   (cli->cmd_table[i].help != NULL) ? cli->cmd_table[i].help : "");
  }
}

void cli_feed_byte(cli_shell_t *cli, uint8_t ch)
{
  if (cli == NULL || cli->printf_fn == NULL)
  {
    return;
  }

  /* 合并 \r\n 换行：刚处理过 \r 后紧跟的 \n 直接忽略，避免打印两次提示符 */
  if (ch == '\n' && cli->last_was_cr)
  {
    cli->last_was_cr = false;
    return;
  }

  if (ch == '\r' || ch == '\n')
  {
    cli->last_was_cr = (ch == '\r');
    cli->printf_fn("\r\n");
    cli->line_buf[cli->line_len] = '\0';
    cli_exec_line(cli);
    cli->line_len = 0U;
    cli_print_prompt(cli);
    return;
  }

  cli->last_was_cr = false;

  /* 退格键（BS=0x08 / DEL=0x7F） */
  if (ch == '\b' || ch == 0x7FU)
  {
    if (cli->line_len > 0U)
    {
      cli->line_len--;
      cli->printf_fn("\b \b");
    }
    return;
  }

  /* 仅接收可打印 ASCII 字符 */
  if (ch >= 0x20U && ch <= 0x7EU)
  {
    if (cli->line_len < (CLI_LINE_MAX_LEN - 1U))
    {
      cli->line_buf[cli->line_len++] = (char)ch;
      cli->printf_fn("%c", (char)ch);
    }
  }
}
