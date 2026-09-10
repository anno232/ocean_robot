#!/usr/bin/perl
# ================================================================
# lcdfont.h GBK → UTF-8 字库转换脚本
#
# 只转换这几处, 位图字节(Msk)一个都不动:
#   1. 行首索引字符串:   "XX",   → "YYY",   (GBK 2字节 → UTF-8 3字节)
#   2. 行尾注释:        /*"XX",N*/ → /*"YYY",N*/
#   3. 表头注释里的汉字: /* (12 X 12 , 宋体 ) */
#   4. 结构体: unsigned char Index[2] → unsigned char Index[4]
#
# 用法: perl gbk2utf8_font.pl < lcdfont.h > lcdfont_new.h
# 以后新增字模: 取模工具输出 GBK 格式表 → 贴进 lcdfont.h → 重跑本脚本
# 依赖: git-bash 里的 iconv
# ================================================================
use strict;
use warnings;

sub gbk2utf8 {
    my $gbk = shift;
    my $hex = join '', map { sprintf "\\x%02X", ord($_) } split //, $gbk;
    my $u = `printf '$hex' | iconv -f GBK -t UTF-8 2>/dev/null`;
    if ($u eq '') {
        die "iconv failed for GBK bytes: " . unpack("H*", $gbk) . "\n";
    }
    return $u;
}

while (<>) {
    # 1. 行首索引字符串 "XX", → 无大括号的十六进制字节
    #    注意: 不能用 {0xE8,0xBE,0xBE,0x00}, 这种带括号形式——
    #    括号会"终结"结构体初始化组, 导致后面的位图字节错位
    if (/^"(.{2})",/) {
        my $u = gbk2utf8($1);
        my $hex = join ',', map { sprintf "0x%02X", ord($_) } split //, $u;
        s/^"..",/$hex,0x00,/;
    }
    # 2. 行尾注释 /*"XX",N*/
    if (/\/\*"(.{2})",\d+\*\/\s*$/) {
        my $gb = $1;
        my $u = gbk2utf8($gb);
        s{\Q/*"$gb",\E}{/*"$u",};
    }
    # 3. 表头注释里的汉字 (/* (12 X 12 , 宋体 ) */)
    if (/\/\* \(/) {
        s/([\x81-\xFE][\x40-\x7E\x80-\xFE])/gbk2utf8($1)/ge;
    }
    # 4. Index[2] → Index[4]
    s/unsigned char Index\[2\]/unsigned char Index[4]/g;
    print;
}
