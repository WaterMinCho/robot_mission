# 2024 Tesla Model 3 외형

- 원작은 [RBLXSupercars](https://sketchfab.com/RBLXSupercars)의 [2024 Tesla Model 3](https://sketchfab.com/3d-models/2024-tesla-model-3-fd22be415215453693d67e33aa7812d0)입니다. 원작 링크와 작가 이름은 GLB 파일에 기록된 값입니다.
- 배포 페이지는 [brandonleong28의 Tesla Model 3 2024](https://sketchfab.com/3d-models/tesla-model-3-2024-36c52f3f89f6439c90310f14e8ff33f2)입니다. [PromptMiles가 보관한 사본과 출처 기록](https://github.com/erictfree/Carbon-Footprint-AI-Visualizer/tree/af4bef33ca371b24c1f043486f09a13571f4919b/models/tesla-model-3-2024)을 사용했습니다.
- 원본 GLB의 라이선스 표기는 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)입니다. 파일을 다시 배포할 때는 이 출처와 변경 내역을 함께 보관해 주세요. Tesla의 공식 배포물이나 인증 모델이 아닙니다.
- 두 파일 모두 미터 단위, ROS 좌표계로 변환했습니다. 앞뒤 바퀴 중심 간격을 26cm로 맞추고 원본 텍스처를 단색 재질로 바꿨습니다. ROS 2 Jazzy의 RViz에서 확인한 화면을 함께 담았습니다.
- model3-silver.dae는 원본 비율과 네 바퀴를 유지한 은색 전시용 모형입니다. 바퀴까지 한 파일에 들어 있습니다.
- model3-shell.dae는 기존 로봇의 바퀴와 센서를 사용할 수 있도록 차체 폭과 높이를 조정하고 차량 바퀴의 주요 형상을 덜어냈습니다. 빨간색을 입히고 카메라 지지대를 추가했습니다. 바퀴와 센서는 robot_mission의 기존 링크를 사용합니다. 이 파일은 시각화용이며 물리적 충돌 형상을 포함하지 않습니다.
