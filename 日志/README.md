# 日志 — serial_logger 的写入目录

`../tools/serial_logger.ps1` 默认把串口输出按天写到这里：`日志/bike_yyyy-MM-dd.log`
（UTF-8 无 BOM，跨天自动切文件）。

**本目录现在为空是正常的**：开发期（2026-11-07 ~ 11-14）产生的 6 个原始日志已在
2026-11-30 整理时移入 [../_归档/原始串口日志_2026-11-07至11-14/](../_归档/原始串口日志_2026-11-07至11-14/)，
结论与场景见 [../实测数据/README.md](../实测数据/README.md)。

重新采集：先复位板子，再在工程目录下执行

```powershell
pwsh -File tools\serial_logger.ps1
```

用法与参数见 [../tools/README.md](../tools/README.md)。
