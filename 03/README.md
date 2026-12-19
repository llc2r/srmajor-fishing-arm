# 03 · 数学科研｜二元二次型的下降法与指数丢番图方程 2ᵃ − 2 = qᵇ − q

项目主导 · 赵庆涵。团队交流与辅助 · 吴峻瑶、刘禄成、于谦。

## A308394 · 两种写法，一个答案

若正整数 N 同时等于 2 的正整数次幂减 2 和奇素数 q 的正整数次幂减 q，则 N = 6。反向例子是 2³ − 2 = 3² − 3。两个奇素数底的情形未解决。

## 演示
浏览器打开 web/index.html 或在仓库根目录执行 `python -m http.server 8080 --directory web --bind 127.0.0.1` 后访问 http://127.0.0.1:8080 。默认结果含 6 和 2184，指数上限改成 4 后只剩 6。有限枚举只作演示。正式部署只需将 web 内的 index.html 放入团队 HTTPS 静态站点目录，无后端和密钥。

## 验证
Python 3.10+、elan、Git。首次需联网下载 Lean 4.33.1 及 Mathlib。仓库根目录依次执行

```
python scripts/test_descent.py
lake update
lake exe cache get
lake env python verify.py
```

检查 OMA.solution 与 audited_base_two 的公理输出，允许 propext、Classical.choice、Quot.sound。verify.py 在临时目录编译上游声明及归约，再追加本地分支测试。官方检查仅覆盖主证明 proofs/oeis-a308394.R1.H1.lean。其他两份证明是同一分支的备选实现，不参与主测试。scripts/explore.py 为探索代码。

[原始提交](https://github.com/lefttosolve2/open-math-agents/pull/322003) · [官方日志](https://github.com/lefttosolve2/open-math-agents/actions/runs/50484255493/job/155772764775)
原始提交账号 yichixingguang666。声明及归约来自 Left to Solve，详见 LICENSE、NOTICE 及文件署名。数学依据为 Reese Scott, J. Number Theory 44 (1993), Theorem 3。

## 本机快速复验
如已备好匹配的 OMA 缓存，在本目录执行 `python -X utf8 verify_cached.py`。可将 formal-conjectures 的绝对目录作为首个参数传入。脚本检查 Lean 和 Mathlib 版本、从临时目录编译主证明与分支测试，并检查两条公理输出。没有缓存时请按上方 Lake 路径准备。
