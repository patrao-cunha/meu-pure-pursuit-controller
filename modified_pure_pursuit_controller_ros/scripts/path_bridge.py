#!/usr/bin/env python3

import actionlib
from nav_msgs.msg import Path
from pure_pursuit_controller.msg import FollowPathAction, FollowPathGoal
import rospy


class PathBridge:

    def __init__(self):
        rospy.init_node("path_bridge_node", anonymous=False)

        rospy.loginfo(
            "A iniciar o nó Path Bridge (move_base -> Pure Pursuit)..."
        )

        # 1. Cria o cliente de ação para comunicação com o Pure Pursuit C++
        self.action_client = actionlib.SimpleActionClient(
            "follow_path", FollowPathAction
        )

        rospy.loginfo(
            "A aguardar pelo Action Server 'follow_path' do Pure Pursuit..."
        )
        server_found = self.action_client.wait_for_server(rospy.Duration(10.0))

        if not server_found:
            rospy.logerr(
                "Servidor 'follow_path' não encontrado! Confirma se o PurePursuitControllerNode está a correr."
            )
        else:
            rospy.loginfo(
                "Conetado com sucesso ao Pure Pursuit Action Server!"
            )

        # 2. Subscreve o tópico de plano global gerado pelo move_base
        self.path_sub = rospy.Subscriber(
            "/move_base/GlobalPlanner/plan", Path, self.path_callback
        )

    def path_callback(self, msg):
        """Função chamada sempre que o move_base/GlobalPlanner gera uma nova rota."""
        if not msg.poses:
            rospy.logwarn("Caminho recebido está vazio! Ignorando...")
            return

        rospy.loginfo(
            "Novo caminho recebido com %d waypoints. A enviar para o Pure Pursuit...",
            len(msg.poses),
        )

        # Prepara a mensagem de Goal para o servidor em C++
        goal = FollowPathGoal()
        goal.path = msg

        # Envia o objetivo e define as funções de feedback/conclusão
        self.action_client.send_goal(
            goal,
            done_cb=self.done_cb,
            active_cb=self.active_cb,
            feedback_cb=self.feedback_cb,
        )

    def active_cb(self):
        rospy.loginfo("Pure Pursuit: O seguimento do caminho FOI INICIADO.")

    def feedback_cb(self, feedback):
        # Mostra o progresso no terminal a cada 2 segundos para não encher o ecrã
        rospy.loginfo_throttle(
            2.0,
            f"Progresso: Waypoint [{feedback.current_waypoint}] | Distância restante: {feedback.distance_to_goal:.2f}m",
        )

    def done_cb(self, status, result):
        if result and result.success:
            rospy.loginfo("Pure Pursuit: OBJETIVO ATINGIDO COM SUCESSO!")
        else:
            msg = result.message if result else "Cancelado ou Interrompido"
            rospy.logwarn(f"Pure Pursuit: A execução do caminho terminou: {msg}")


if __name__ == "__main__":
    try:
        bridge = PathBridge()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Nó Path Bridge encerrado.")
