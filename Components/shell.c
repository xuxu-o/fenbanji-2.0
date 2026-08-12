
#include "shell.h"
#include <string.h>

/* 私有变量 ----------------------------------------------------------------*/
static char s_line_buf[SHELL_MAX_CMD_LEN];  /* 行缓冲区 */
static uint8_t s_line_pos = 0;               /* 当前输入位置 */

static shell_cmd_t s_cmd_table[SHELL_MAX_CMDS]; /* 命令注册表 */
static uint8_t s_cmd_count = 0;                  /* 已注册命令数 */

static shell_write_fn_t s_write_fn = NULL;       /* 输出函数指针 */

/* 私有函数声明 ------------------------------------------------------------*/
static void Shell_Execute(void);
static int Shell_Parse(char *line, char *argv[], int max_args);
static int Shell_StrCaseCmp(const char *s1, const char *s2);

/* 内置命令 ----------------------------------------------------------------*/
static int Cmd_Help(int argc, char *argv[]);

/* API 实现 ----------------------------------------------------------------*/

/**
 * @brief 初始化 Shell
 */
int Shell_Init(shell_write_fn_t write_fn)
{
    if (write_fn == NULL) {
        return -1;
    }
    
    s_write_fn = write_fn;
    s_line_pos = 0;
    s_cmd_count = 0;
    memset(s_line_buf, 0, sizeof(s_line_buf));
    memset(s_cmd_table, 0, sizeof(s_cmd_table));
    
    /* 注册内置 HELP 命令 */
    Shell_Register("HELP", Cmd_Help, "List all commands");
    
    s_write_fn("\r\n[Shell Ready]\r\n> ");
    return 0;
}

/**
 * @brief 注册命令
 */
int Shell_Register(const char *name, shell_cmd_func_t handler, const char *help)
{
    if (name == NULL || handler == NULL) {
        return -1;
    }
    
    if (s_cmd_count >= SHELL_MAX_CMDS) {
        return -1;  /* 命令表已满 */
    }
    
    s_cmd_table[s_cmd_count].name = name;
    s_cmd_table[s_cmd_count].handler = handler;
    s_cmd_table[s_cmd_count].help = help;
    s_cmd_count++;
    
    return 0;
}

/**
 * @brief 输入一个字符
 */
void Shell_Input(uint8_t byte)
{
    /* 回车或换行：执行命令 */
    if (byte == '\r' || byte == '\n') {
        if (s_line_pos > 0) {
            s_line_buf[s_line_pos] = '\0';
            s_write_fn("\r\n");
            Shell_Execute();
        }
        s_line_pos = 0;
        memset(s_line_buf, 0, sizeof(s_line_buf));
        s_write_fn("> ");
        return;
    }
    
    /* Backspace 删除 (0x08 或 0x7F) */
    if (byte == 0x08 || byte == 0x7F) {
        if (s_line_pos > 0) {
            s_line_pos--;
            s_line_buf[s_line_pos] = '\0';
            s_write_fn("\b \b");  /* 回退、空格覆盖、再回退 */
        }
        return;
    }
    
    /* 忽略不可打印字符 */
    if (byte < 0x20 || byte > 0x7E) {
        return;
    }
    
    /* 存入缓冲区 */
    if (s_line_pos < SHELL_MAX_CMD_LEN - 1) {
        s_line_buf[s_line_pos++] = (char)byte;
        /* 回显 */
        char echo[2] = {(char)byte, '\0'};
        s_write_fn(echo);
    }
}

/**
 * @brief Shell 输出函数
 */
void Shell_Print(const char *str)
{
    if (s_write_fn != NULL && str != NULL) {
        s_write_fn(str);
    }
}

/* 私有函数实现 ------------------------------------------------------------*/

/**
 * @brief 执行命令
 */
static void Shell_Execute(void)
{
    char *argv[SHELL_MAX_ARGS];
    int argc;
    
    /* 解析命令行 */
    argc = Shell_Parse(s_line_buf, argv, SHELL_MAX_ARGS);
    if (argc == 0) {
        return;  /* 空命令 */
    }
    
    /* 查找并执行命令 */
    for (uint8_t i = 0; i < s_cmd_count; i++) {
        if (Shell_StrCaseCmp(argv[0], s_cmd_table[i].name) == 0) {
            int ret = s_cmd_table[i].handler(argc, argv);
            if (ret != 0) {
                Shell_Print("[Error]\r\n");
            }
            return;
        }
    }
    
    /* 未找到命令 */
    Shell_Print("Unknown command: ");
    Shell_Print(argv[0]);
    Shell_Print("\r\nType 'HELP' for list.\r\n");
}

/**
 * @brief 解析命令行，分割参数
 */
static int Shell_Parse(char *line, char *argv[], int max_args)
{
    int argc = 0;
    char *p = line;
    
    while (*p != '\0' && argc < max_args) {
        /* 跳过空格 */
        while (*p == ' ') {
            p++;
        }
        
        if (*p == '\0') {
            break;
        }
        
        /* 记录参数起始位置 */
        argv[argc++] = p;
        
        /* 找到参数结束位置 */
        while (*p != ' ' && *p != '\0') {
            p++;
        }
        
        /* 分割 */
        if (*p != '\0') {
            *p++ = '\0';
        }
    }
    
    return argc;
}

/**
 * @brief 不区分大小写的字符串比较
 */
static int Shell_StrCaseCmp(const char *s1, const char *s2)
{
    while (*s1 && *s2) {
        char c1 = *s1;
        char c2 = *s2;
        
        /* 转小写 */
        if (c1 >= 'A' && c1 <= 'Z') c1 += 32;
        if (c2 >= 'A' && c2 <= 'Z') c2 += 32;
        
        if (c1 != c2) {
            return c1 - c2;
        }
        s1++;
        s2++;
    }
    return *s1 - *s2;
}

/* 内置命令实现 ------------------------------------------------------------*/

/**
 * @brief HELP 命令 - 列出所有命令
 */
static int Cmd_Help(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    
    Shell_Print("Available commands:\r\n");
    for (uint8_t i = 0; i < s_cmd_count; i++) {
        Shell_Print("  ");
        Shell_Print(s_cmd_table[i].name);
        if (s_cmd_table[i].help != NULL) {
            Shell_Print(" - ");
            Shell_Print(s_cmd_table[i].help);
        }
        Shell_Print("\r\n");
    }
    return 0;
}
