from pymavlink import mavutil
import enum
import math
import time
import socket
import types

class Drone:
    default_timeout = 30  # Timeout padrão para operações, em segundos
    def __init__(self, connection_string, baud=115200, source_system=255):
        """
        Inicializa uma instância de Drone estabelecendo uma conexão MAVLink usando e espera
        por um heartbeat e configura o mapeamento de modos de voo se disponível.
        
        Recebe:
        - connection_string: string de conexão para o drone (ex: "tcp:IP:PORTA", "udp:IP:PORTA" ou "serial:DEVICE")
        - baud: taxa de transmissão para conexões seriais (padrão: 115200)
        - source_system: ID do sistema de origem para mensagens MAVLink (padrão: 255)

        Levanta:
        - DroneError: para erros de socket ou falhas gerais na conexão.
        - DroneTimeout: se a conexão ou o heartbeat não forem estabelecidos dentro do timeout.
        """
        try:
            self.connection = mavutil.mavlink_connection(connection_string, baud, source_system)
            self.connection.wait_heartbeat()
        except socket.socket_timeout as e:
            raise DroneTimeout(f"Timeout ao tentar conectar ao drone: {e}")
        except (socket.gaierror, socket.error) as e:
            raise DroneUnavailable(f"Erro de socket ao tentar conectar ao drone: {e}")
        except Exception as e:
            raise DroneError(f"Falha ao conectar ao drone: {e}")

        """ Grava as informações pertinentes do drone para uso posterior """
        self.info = types.SimpleNamespace(
            target_system=self.connection.target_system,
            target_component=self.connection.target_component,
            connection_string=connection_string
        )

        self.mode_mapping = self.connection.mode_mapping()
        if self.mode_mapping:
            self.mode = enum.StrEnum("Mode", {k: k for k in self.mode_mapping.keys()})

        """ Solicita o envio de streams de dados de posição do drone """
        self.connection.mav.request_data_stream_send(
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            10,     # Taxa de atualização em Hz
            1       # Iniciar o stream
        )

    def __del__(self):
        """ Fecha a conexão MAVLink ao destruir a instância do Drone """
        if hasattr(self, 'connection') and self.connection:
            self.connection.close()

    def get_info(self):
        """
        Dispões as informações do drone armazenadas no objeto.

        Retorna:
        - drone.info: Um objeto SimpleNamespace com os seguintes atributos:
            - target_system: ID do sistema de destino do drone
            - target_component: ID do componente de destino do drone
            - connection_string: string de conexão usada para se conectar ao drone
        """
        return self.info

    def arm(self, timeout=default_timeout):
        """
        Envia um comando de Arm para o drone e espera um timeout em segundos ou até que os
        motores sejam armados.

        Recebe:
        - timeout: tempo máximo para aguardar os motores armarem, em segundos (padrão: 30)

        Levanta:
        - CommandRejected: se o comando de armamento for rejeitado pelo drone.
        - DroneTimeout: se os motores não forem armados dentro do timeout.
        """

        """ Retorna imediatamente se os motores já estiverem armados """
        if self.connection.motors_armed():
            return

        self.connection.arducopter_arm()
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de recebimento do comando de armamento")
        
        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de armamento rejeitado")

        """ Espera até que os motores estejam armados ou até que o timeout seja atingido """
        start_time = time.time()
        while time.time() < start_time + timeout:
            _ = self.connection.wait_heartbeat()
            if self.connection.motors_armed():
                return
            
        raise DroneTimeout("Timeout excedido ao tentar armar os motores")
    
    def disarm(self, timeout=default_timeout):
        """
        Envia um comando de Disarm para o drone e espera um timeout em segundos ou até que os
        motores sejam desarmados.

        Recebe:
        - timeout: tempo máximo para aguardar os motores desarmarem, em segundos (padrão: 30)

        Levanta:
        - CommandRejected: se o comando de desarmamento for rejeitado pelo drone.
        - DroneTimeout: se os motores não forem desarmados dentro do timeout.
        """

        """ Retorna imediatamente se os motores já estiverem desarmados """
        if not self.connection.motors_armed():
            return

        self.connection.arducopter_disarm()
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de recebimento do comando de desarmamento")

        """ Espera até que os motores estejam desarmados ou até que o timeout seja atingido """
        start_time = time.time()
        while time.time() < start_time + timeout:
            _ = self.connection.wait_heartbeat()
            if not self.connection.motors_armed():
                return
            
        raise DroneTimeout("Timeout excedido ao tentar desarmar os motores")

    def get_mode(self, timeout=default_timeout):
        """
        Obtém o modo de voo atual do drone, aguardando uma mensagem de heartbeat dentro do timeout especificado.

        Recebe:
        - timeout: tempo máximo para aguardar a mensagem de heartbeat, em segundos (padrão: 30)

        Retorna:
        - mode: string representando o modo de voo atual do drone (ex: Drone.mode.GUIDED, Drone.mode.STABILIZE, etc.)

        Levanta:
        - DroneTimeout: se o timeout for excedido ao aguardar a mensagem de heartbeat ou se a resposta for inesperada.
        """
        start_time = time.time()
        while time.time() - start_time < timeout:
            msg = self.connection.recv_match(type='HEARTBEAT', blocking=True, timeout=timeout)
            if msg and self.mode_mapping and msg.custom_mode in self.mode_mapping.values():
                for mode_name, mode_value in self.mode_mapping.items():
                    if mode_value == msg.custom_mode:
                        return mode_name

        raise DroneTimeout("Timeout excedido ao aguardar modo de voo do drone")

    def set_mode(self, mode, timeout=default_timeout):
        """
        Envia um comando para alterar o modo de voo do drone e aguarda a confirmação
        via mensagem de heartbeat.
        
        Recebe:
        - mode: string representando o modo de voo desejado (ex: Drone.mode.GUIDED, Drone.mode.STABILIZE, etc.)
        - timeout: tempo máximo para aguardar a confirmação do modo via heartbeat, em segundos (padrão: 30)

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - BadMode: se o modo for desconhecido.
        - DroneTimeout: se o timeout for excedido.
        """

        """ Verifica se o drone já está no modo desejado e retorna imediatamente se for o caso """
        if self.get_mode() == mode:
            return

        """ Verifica se o modo solicitado é válido """
        if self.mode_mapping is None or mode not in self.mode_mapping:
            raise BadMode(mode)
        
        """ Envia o comando para alterar o modo de voo do drone e verifica o recebimento do comando """
        self.connection.set_mode(mode)
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de recebimento do comando de modo")
        
        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de modo rejeitado")

        """ Aguarda o HEARTBEAT e verifica se o campo custom_mode corresponde ao modo solicitado """
        start_time = time.time()
        while time.time() - start_time < timeout:
            remaining_time = timeout - (time.time() - start_time)
            if self.get_mode(timeout=remaining_time) == mode:
                return

        raise DroneTimeout("Timeout excedido ao definir modo para %s" % mode)
    
    def takeoff(self, target_altitude, timeout=default_timeout):
        """
        Envia um comando de decolagem para o drone com uma altitude desejada e aguarda uma confirmação,
        mas não espera até que a altitude seja atingida.

        Recebe:
        - target_altitude: altitude desejada para decolagem em metros
        - timeout: tempo máximo para aguardar a confirmação do comando de decolagem, em segundos (padrão: 30)

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - DroneTimeout: se o timeout for excedido.
        - CommandRejected: se o comando for rejeitado.
        - UnexpectedResponse: se a resposta for inesperada.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de decolagem """
        if not self.connection.motors_armed():
            raise NotArmed()
        
        """ Envia o comando de decolagem com a altitude desejada """
        self.connection.mav.command_long_send(
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,                  # confirmação
            0, 0, 0, 0, 0, 0,   # params 1-6: não utilizados
            target_altitude     # param 7: altitude de decolagem
        )

        """ Verifica se o drone aceitou o comando de decolagem """
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de decolagem")
        
        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de decolagem rejeitado")

        if msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
            return
        
        raise UnexpectedResponse("ACK inesperado para comando %d" % msg.command)

    def land(self, timeout=default_timeout):
        """
        Envia um comando de pouso para o drone e aguarde uma confirmação, este metodo não aguarda
        o drone pousar completamente.

        Recebe:
        - timeout: tempo máximo para aguardar a confirmação do comando de pouso, em segundos

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - CommandRejected: se o comando for rejeitado.
        - DroneTimeout: se o timeout for excedido.
        """

        """ Verifica se o drone já está no modo LAND e retorna imediatamente se for o caso """
        if self.get_mode() == self.mode.LAND:
            return

        """ Verifica se os motores estão armados antes de enviar o comando de pouso """
        if not self.connection.motors_armed():
            raise NotArmed()
        
        """ Envia o comando de pouso para o drone """
        self.connection.mav.command_long_send(
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0,                      # confirmação
            0, 0, 0, 0, 0, 0, 0     # params 1-7: não utilizados
        )

        """
        Verifica se o comando de pouso foi aceito dentro do timeout especificado
        mas não espera até que o drone pouse completamente, apenas verifica se o comando foi aceito
        """
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de pouso")

        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de pouso rejeitado")

        if msg.command == mavutil.mavlink.MAV_CMD_NAV_LAND:
            return

        raise UnexpectedResponse("ACK inesperado para comando %d" % msg.command)
    
    def return_to_launch(self, timeout=default_timeout):
        """
        Envia um comando de retorno ao local de lançamento (RTL) para o drone e aguarda uma confirmação,
        este método não aguarda o drone retornar.

        Recebe:
        - timeout: tempo máximo para aguardar a confirmação do comando de RTL, em segundos

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - CommandRejected: se o comando for rejeitado.
        - DroneTimeout: se o timeout for excedido.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de RTL """
        if not self.connection.motors_armed():
            raise NotArmed()
        
        """ Envia o comando de RTL para o drone """
        self.connection.set_mode_rtl()

        """
        Verifica se o comando de RTL foi aceito dentro do timeout especificado
        mas não espera até que o drone retorne completamente, apenas verifica se o comando foi aceito
        """
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de retorno ao local de lançamento")

        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de retorno ao local de lançamento rejeitado")

        if msg.command == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
            return

        raise UnexpectedResponse("ACK inesperado para comando %d" % msg.command)
    
    def get_altitude(self, timeout=default_timeout):
        """
        Obtém a altitude atual do drone em metros relativa a altitude de lancamento, aguardando uma
        mensagem GLOBAL_POSITION_INT dentro do timeout especificado.
        
        Recebe:
        - timeout: tempo máximo para aguardar a mensagem de altitude, em segundos (padrão: 30)

        Retorna:
        - altitude: altitude atual do drone em metros

        Levanta:
        - DroneTimeout: se o timeout for excedido ao aguardar a mensagem de altitude ou se a resposta for inesperada.
        """

        """ Limpa a fila de mensagens GLOBAL_POSITION_INT para obter a leitura mais recente da altitude """
        while self.connection.recv_match(type='GLOBAL_POSITION_INT', blocking=False):
            pass
        
        """
        Le a próxima mensagem GLOBAL_POSITION_INT e extrai a altitude relativa ao local de lançamento (relative_alt) em metros
        e converte de milímetros para metros
        """
        msg = self.connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar altitude do drone")
        
        return msg.relative_alt / 1000.0
    
    def set_altitude(self, target_altitude, timeout=default_timeout):
        """
        Envia um comando para alterar a altitude do drone.

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de altitude """
        if not self.is_armed():
            raise NotArmed()
        
        """
        Envia o comando para definir a altitude drone
        No frame NED, Z aponta para baixo, então a altitude deve ser negativa
        """
        self.connection.mav.set_position_target_local_ned_send(
            0,                          # tempo em milissegundos (0 para usar o tempo atual)
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b110111111000,             # máscara de tipo de posição
            0, 0, -target_altitude,     # posição X, Y, Z
            0, 0, 0,                    # velocidade X, Y, Z 
            0, 0, 0,                    # aceleração X, Y, Z
            0, 0                        # yaw, yaw_rate
        )

        """
        Eu não sei como confirmar que o drone recebeu este comando.
        """

    def goto_local(self, target_x, target_y, target_z=0, timeout=default_timeout):
        """
        Envia um comando para mover o drone para uma posição local NED específica.

        Recebe:
        - target_x: posição alvo em metros no eixo X (norte)
        - target_y: posição alvo em metros no eixo Y (leste)
        - target_z: posição alvo em metros no eixo Z (opcional, não enviar manter altitude atual)
        - timeout: tempo máximo para aguardar a confirmação do comando, em segundos (padrão: 30)

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de movimento """
        if not self.is_armed():
            raise NotArmed()

        """
        Envia o comando para mover o drone para a posição local NED especificada
        No frame NED, Z aponta para baixo, então a altitude deve ser negativa
        """
        self.connection.mav.set_position_target_local_ned_send(
            0,                              # tempo em milissegundos (0 para usar o tempo atual)
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            0b110111111000,                 # máscara de tipo de posição
            target_x, target_y, -target_z,  # posição X, Y, Z (Z negado: NED aponta para baixo)
            0, 0, 0,                        # velocidade X, Y, Z 
            0, 0, 0,                        # aceleração X, Y, Z
            0, 0                            # yaw, yaw_rate
        )

        """
        Eu não sei como confirmar que o drone recebeu este comando.
        """
    
    def goto_global(self, target_lat, target_lon, target_alt=-1, timeout=default_timeout):
        """
        Envia um comando para mover o drone para uma posição global específica.

        Recebe:
        - target_lat: latitude alvo em graus
        - target_lon: longitude alvo em graus
        - target_alt: altitude alvo em metros (opcional, se negativo mantém altitude atual)
        - timeout: tempo máximo para aguardar a confirmação do comando, em segundos (padrão: 30)

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de movimento """
        if not self.is_armed():
            raise NotArmed()

        """ Se target_alt não foi enviado, mantém a altitude atual do drone """
        if target_alt == -1:
            target_alt = self.get_altitude(timeout=timeout)

        """
        Envia o comando para mover o drone para a posição global especificada
        No frame GLOBAL_RELATIVE_ALT, a altitude é relativa ao local de lançamento
        """
        self.connection.mav.set_position_target_global_int_send(
            0,                              # tempo em milissegundos (0 para usar o tempo atual)
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b110111111000,                 # máscara de tipo de posição
            int(target_lat * 1e7),          # latitude em graus * 1e7
            int(target_lon * 1e7),          # longitude em graus * 1e7
            target_alt,                     # altitude em metros
            0, 0, 0,                        # velocidade X, Y, Z 
            0, 0, 0,                        # aceleração X, Y, Z
            0, 0                            # yaw, yaw_rate
        )

        """
        Eu não sei como confirmar que o drone recebeu este comando.
        """

    def get_velocity(self, timeout=default_timeout):
        """
        Obtém a velocidade atual do drone em m/s relativa ao solo, aguardando uma
        mensagem GLOBAL_POSITION_INT dentro do timeout especificado.
        
        Recebe:
        - timeout: tempo máximo para aguardar a mensagem de velocidade, em segundos (padrão: 30)

        Retorna:
        - velocity: tupla (vx, vy, vz) representando a velocidade atual do drone em m/s

        Levanta:
        - DroneTimeout: se o timeout for excedido ao aguardar a mensagem de velocidade ou se a resposta for inesperada.
        """

        """ Limpa a fila de mensagens GLOBAL_POSITION_INT para obter a leitura mais recente da velocidade """
        while self.connection.recv_match(type='GLOBAL_POSITION_INT', blocking=False):
            pass

        """ Le a próxima mensagem GLOBAL_POSITION_INT e extrai as velocidades em cm/s, converte para m/s e retorna como uma tupla (vx, vy, vz) """
        msg = self.connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar velocidade do drone")
        
        """ Converte de cm/s para m/s """
        vx = msg.vx / 100.0  
        vy = msg.vy / 100.0
        vz = msg.vz / 100.0
        return (vx, vy, vz)
    
    def stop(self, timeout=default_timeout):
        """
        Envia um comando para parar o drone, ou seja, para que ele mantenha a posição atual.

        Recebe:
        - timeout: tempo máximo para aguardar a confirmação do comando, em segundos (padrão: 30)

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de movimento """
        if not self.is_armed():
            raise NotArmed()

        """
        Envia o comando para mover o drone para a posição local NED especificada
        No frame NED, Z aponta para baixo, então a altitude deve ser negativa
        """
        self.connection.mav.set_position_target_local_ned_send(
            0,                              # tempo em milissegundos (0 para usar o tempo atual)
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            0b110111000111,                 # máscara de tipo de velocidade
            0, 0, 0,                        # posição X, Y, Z
            0, 0, 0,                        # velocidade X, Y, Z 
            0, 0, 0,                        # aceleração X, Y, Z
            0, 0                            # yaw, yaw_rate
        )
    
    def is_stopped(self, tolerance=0.1, timeout=default_timeout):
        """
        Verifica se o drone está praticamente parado, ou seja, se a velocidade é próxima de zero dentro de uma tolerância.

        Recebe:
        - tolerance: valor em m/s para considerar o drone como parado (padrão: 0.1 m/s)
        - timeout: tempo máximo para aguardar a mensagem de velocidade, em segundos (padrão: 30)

        Retorna:
        - True se o drone estiver parado dentro da tolerância, False caso contrário

        Levanta:
        - DroneTimeout: se o timeout for excedido ao aguardar a mensagem de velocidade ou se a resposta for inesperada.
        """
        vx, vy, vz = self.get_velocity(timeout=timeout)
        if math.isclose(vx, 0, abs_tol=tolerance) and math.isclose(vy, 0, abs_tol=tolerance) and math.isclose(vz, 0, abs_tol=tolerance):
            return True
        
        return False
    
    def is_armed(self):
        """
        Verifica se os motores do drone estão armados.

        Retorna:
        - True se os motores estiverem armados, False caso contrário
        """
        return self.connection.motors_armed()
    
    def is_landed(self, tolerance=0.1, timeout=default_timeout):
        """
        Verifica se o drone está pousado, ou seja, se a altitude é próxima de zero e a velocidade é próxima de zero dentro de uma tolerância.

        Recebe:
        - tolerance: valor em metros para considerar o drone como pousado (padrão: 0.1 m)
        - timeout: tempo máximo para aguardar as mensagens de altitude e velocidade, em segundos (padrão: 30)

        Retorna:
        - True se o drone estiver pousado dentro da tolerância, False caso contrário

        Levanta:
        - DroneTimeout: se o timeout for excedido ao aguardar as mensagens de altitude ou velocidade ou se as respostas forem inesperadas.
        """
        if not self.is_armed():
            return True
        
        altitude = self.get_altitude(timeout=timeout)
        if math.isclose(altitude, 0, abs_tol=tolerance) and self.is_stopped(tolerance=tolerance, timeout=timeout):
            return True
        return False
        
    def track_gimbal(self, target_pitch, target_yaw, target_pitch_rate=None, target_yaw_rate=None):
        """
        Envia comandos de orientação do gimbal a uma taxa de atualização especificada, permitindo
        que o gimbal se mova suavemente para acompanhar um alvo em movimento. Pode ser usado para
        rastreamento de objetos.

        Recebe:
        - target_pitch: O ângulo de pitch desejado em graus.
        - target_yaw: O ângulo de yaw desejado em graus.
        - pitch_rate_dps: A taxa de mudança de pitch em graus por segundo (opcional, use None para manter a taxa atual).
        - yaw_rate_dps: A taxa de mudança de yaw em graus por segundo (opcional, use None para manter a taxa atual).
        """

        """ Se as taxas de pitch ou yaw não forem fornecidas, mantém a taxa atual do gimbal """
        if target_pitch_rate is None:
            target_pitch_rate = float('NaN')

        if target_yaw_rate is None:
            target_yaw_rate = float('NaN')

        """ Envia o comando para mover o gimbal para a posição alvo usando as taxas de movimento especificadas """
        self.connection.mav.gimbal_manager_set_pitchyaw_send(
            self.connection.target_system,
            self.connection.target_component,
            0x0C,                               # ROLL_LOCK | YAW_LOCK
            0,                                  # GIMBAL_DEVICE_ID primario
            math.radians(target_pitch),         # Angulo de arfagem do gimbal em radianos
            math.radians(target_yaw),           # Angulo de guinada do gimbal em radianos
            math.radians(target_pitch_rate),    # Taxa de mudança do angulo de arfagem em rad/s (NaN = ignore)
            math.radians(target_yaw_rate),      # Taxa de mudança do angulo de guinada em rad/s (NaN = ignore)    
        )

    def slew_gimbal(self, target_pitch, target_yaw, timeout=default_timeout):
        """
        Envia um comando de reposicionamento do gimbal e aguarda o reconhecimento do comando. O gimbal
        irá se mover para a posição alvo usando as taxas de movimento padrão, e o método aguardará até
        que o comando seja reconhecido ou até que ocorra um timeout.

        Recebe:
        - target_pitch: O ângulo de pitch desejado em graus.
        - target_yaw: O ângulo de yaw desejado em graus.
        - timeout: O tempo máximo para aguardar o reconhecimento do comando, em segundos.

        Levanta:
        - CameraError: Se ocorrer um erro ao enviar o comando ou aguardar o reconhecimento.
        """
        
        """ Envia o comando para mover o gimbal para a posição alvo usando as taxas de movimento especificadas """
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            1000,           # MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW
            0,
            target_pitch,   # Angulo de arfagem do gimbal em graus
            target_yaw,     # Angulo de guinada do gimbal em graus
            float('NaN'),   # Taxa de mudança do angulo de arfagem em rad/s (NaN = ignore)
            float('NaN'),   # Taxa de mudança do angulo de guinada em rad/s (NaN = ignore)
            0,              # GIMBAL_MANAGER_FLAGS 
            0,              # GIMBAL_DEVICE_ID primario
            0,              # não utilizado
        )

        """
        Verifica se o comando de movimento do Gimbal foi aceito dentro do timeout especificado
        mas não espera até que o Gimbal se mova completamente, apenas verifica se o comando foi aceito
        """
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de movimento do gimbal")

        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de movimento do gimbal rejeitado")

        if msg.command == mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
            return

class DroneError(Exception):
    """ Erro base para operações do drone. """
    def __init__(self, msg="Erro no drone"):
        super().__init__(msg)

class DroneUnavailable(DroneError):
    """ Erro ao tentar conectar ou se comunicar com o drone. """
    def __init__(self, msg="Drone indisponível"):
        super().__init__(msg)

class DroneTimeout(DroneError):
    """ Timeout excedido durante uma operação do drone. """
    def __init__(self, msg="Timeout excedido"):
        super().__init__(msg)

class CommandRejected(DroneError):
    """ Comando rejeitado pelo drone. """
    def __init__(self, msg="Comando rejeitado pelo drone"):
        super().__init__(msg)

class BadMode(DroneError):
    """ Modo de voo desconhecido. """
    def __init__(self, mode=""):
        super().__init__(f"Modo de voo desconhecido: {mode}" if mode else "Modo de voo desconhecido")

class NotArmed(DroneError):
    """ O drone deve estar armado para executar esta ação. """
    def __init__(self, msg="O drone deve estar armado para executar esta ação"):
        super().__init__(msg)

class UnexpectedResponse(DroneError):
    """ Resposta inesperada do drone. """
    def __init__(self, msg="Resposta inesperada do drone"):
        super().__init__(msg)