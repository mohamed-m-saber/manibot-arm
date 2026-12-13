#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import csv
import copy
import itertools
import os
import cv2 as cv
import numpy as np
import mediapipe as mp
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from arm_control_py.keypoint_classifier import KeyPointClassifier

class HandNumberPublisher(Node):
    def __init__(self):
        super().__init__('hand_number_publisher')
        self.pub = self.create_publisher(Int32, '/hand_number', 10)
        # Camera
        self.cap = cv.VideoCapture(0)
        self.cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv.CAP_PROP_FPS, 30)
        # MediaPipe
        self.hands = mp.solutions.hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.5,
        )
        # Classifier + labels
        self.classifier = KeyPointClassifier()
        csv_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'keypoint_classifier', 'keypoint_classifier_label.csv')
        with open(csv_path, encoding='utf-8-sig') as f:
            self.labels = [row[0] for row in csv.reader(f)]
        self.timer = self.create_timer(1.0 / 30, self.loop)
        self.get_logger().info('Publishing hand numbers on /hand_number')

    def loop(self):
        ret, frame = self.cap.read()
        if not ret:
            return
        frame = cv.flip(frame, 1)
        rgb   = cv.cvtColor(frame, cv.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        results = self.hands.process(rgb)
        rgb.flags.writeable = True
        number = -1
        if results.multi_hand_landmarks:
            hand_lms = results.multi_hand_landmarks[0]
            landmark_list = self._get_landmarks(frame, hand_lms)
            processed     = self._normalize(landmark_list)
            hand_sign_id  = self.classifier(processed)
            label         = self.labels[hand_sign_id]
            if label.startswith('Number'):
                number = int(label.split()[-1])
                self.get_logger().info(f'Detected: {number}')
                self.pub.publish(Int32(data=number))
        cv.imshow('Hand Number', frame)
        if cv.waitKey(1) == 27:
            rclpy.shutdown()

    @staticmethod
    def _get_landmarks(image, landmarks):
        h, w = image.shape[:2]
        return [
            [min(int(lm.x * w), w - 1), min(int(lm.y * h), h - 1)]
            for lm in landmarks.landmark
        ]

    @staticmethod
    def _normalize(landmark_list):
        tmp = copy.deepcopy(landmark_list)
        bx, by = tmp[0]
        for i, pt in enumerate(tmp):
            tmp[i] = [pt[0] - bx, pt[1] - by]
        flat = list(itertools.chain.from_iterable(tmp))
        mx   = max(map(abs, flat)) or 1.0
        return [v / mx for v in flat]

    def destroy_node(self):
        self.cap.release()
        cv.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = HandNumberPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
