# Backend

本服务只暴露版本化 Site Console API，并托管生产前端静态文件。开发演示：

```bash
python3 server.py --demo --port 8765
```

生产模式不使用 `--demo`，并且必须绑定明确的现场网卡地址、提供只允许服务账户读取的随机上传令牌。审阅任务从不可变地图版本加载；采集阶段的雷达健康和覆盖数据由 Site Ops ROS 适配器带 Bearer 令牌注入，不得把演示数据当成生产输入。

审阅必须打开一个已封存的 review 地图版本，不能手工传一份散落任务 JSON：

```bash
python3 server.py \
  --host 192.168.123.100 \
  --ingest-token-file /etc/go2/site-console-ingest.token \
  --map-root /data/go2/maps \
  --review-version review-20260802-001 \
  --operator 现场交付员 \
  --potree-runtime-root /opt/go2/potree \
  --static-root /opt/go2/site-console-frontend
```

生产静态目录必须由 `tools/install_site_console_frontend.sh` 生成并带有可复核回执；仓库中被忽略的本地 `frontend/dist` 只用于开发预览，不是部署产物。

也可由制图服务调用 `POST /api/v1/review/open-map`，传入 `versionId` 和 `operator`。后端会校验 manifest 哈希、地图用途和审阅任务契约；前端按该版本加载 Potree，不会跨版本看证据。
