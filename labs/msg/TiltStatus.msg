# Estado de inclinação do veículo
# Treinamento PX4 - criado no lab 3B, usado até o lab 4A.
# O nome do tópico vem do nome do arquivo: TiltStatus.msg -> tilt_status

uint64 timestamp	# [us] tempo desde o boot

float32 roll		# [rad] ângulo de rolagem
float32 pitch		# [rad] ângulo de arfagem
float32 tilt		# [rad] ângulo entre o eixo z do corpo e a vertical
float32 tilt_max	# [rad] maior inclinação desde o último armar
float32 flight_time	# [s] tempo no ar desde o último armar

bool armed		# veículo armado
bool in_air		# veículo no ar (land detector)
bool tilt_exceeded	# tilt acima do limite TRN_TILT_WARN (usado a partir do lab 3C)
