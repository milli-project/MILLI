# Scientific 扩展工位的几何来源

仓库内有两份直接参与工位构建的 STL 原件。文件名经过简化，内容与公开下载的字节一致，尺寸单位为毫米。其他厂商资料、设计比较与本次重建的区分见 NAS 工程中的来源清单。各品牌和型号用于说明设计依据。

| 工位 | 文件与来源 | 用途与使用条件 |
| --- | --- | --- |
| S15 | [NIST Test Artifact online.STL](https://www.nist.gov/document/nist-test-artifact-stlzip) | 美国国家标准与技术研究院发布的增材制造测试件，工程内命名为 `NIST-2014.stl`。采用公开原件，按基准面配准，承载面和测头由独立几何定义。 |
| S22 | [CNCKitchen / Open-Pull](https://github.com/CNCKitchen/Open-Pull/tree/HEAD/CAD/Specimens) | 上游文件 `TensileSpecimen_ISO-527-2-1BA.stl`，工程内命名为 `OpenPull-1BA.stl`。沿用上游的 [GPL-3.0 许可证](OpenPull-COPYING.txt)，保留上游的署名与来源。原始样条几何用于计算夹持区和窄截面。 |

两份文件各自的 SHA-256 校验值如下。

```
f46099714f8dd06096ecb5110124445cb2aea771254a7d1a56202f22db9aa6f7  NIST-2014.stl
de24aa36f22954d777601e2c7b35aa69faa631c15297399a916e5c03bfabfb27  OpenPull-1BA.stl
```

Open-Pull 样条网络对象的 Git blob 标识为 `8522f964afc4ab457a0e04d20b43d458a1c20092`。若继续分发受许可证约束的资料，请保留对应许可和源文件。工程未获仪器制造商认证。
