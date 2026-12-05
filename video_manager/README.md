# Камера CARLA

`video_manager` крепит RGB-камеру к автомобилю по `actor_id`, полученному от Dispatch, и передаёт видео VP8 обратно в Dispatch. Адаптер продолжает управлять шагами симуляции CARLA.

Из корня репозитория установите зависимости и запустите менеджер. Версия Python-пакета `carla` должна совпадать с версией симулятора. В проекте используется CARLA 0.9.16.

```bash
cd video_manager
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt carla==0.9.16
.venv/bin/python main.py
```

Запустите [адаптер](../carla_adapter/README.md) и [Dispatch](../dispatch/README.md), затем нажмите **Включить камеру** на странице `http://localhost:8001/web/`.

| Переменная | Значение по умолчанию |
| --- | --- |
| `DISPATCH_URL` | `http://127.0.0.1:8001` |
| `CARLA_HOST` | `127.0.0.1` |
| `CARLA_PORT` | `2000` |
| `VIDEO_MANAGER_HOST` | `127.0.0.1` |
| `VIDEO_MANAGER_PORT` | `8081` |

Для проверки публикации без симулятора можно запустить менеджер без пакета `carla` и отправить тестовые кадры в Dispatch:

```bash
curl -X POST http://127.0.0.1:8081/video/start \
  -H 'Content-Type: application/json' -d '{"synthetic":true}'
curl http://127.0.0.1:8001/api/video/status
curl -X POST http://127.0.0.1:8001/api/video/stop
```
