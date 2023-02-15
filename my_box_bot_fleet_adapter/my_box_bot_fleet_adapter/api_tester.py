import requests


def test_check_connection():
    response = requests.get('http://127.0.0.1:8000/box_bot/check_connection/')

    if response.status_code == 200:
        print("Connection Successful")
        data = response.json()
        print(str(data))
    else:
        print("Failed to establish connection. Error code:", response.status_code)


def test_position(robot_name):
    response = requests.get(
        f'http://127.0.0.1:8000/box_bot/status/?robot_name={robot_name}')

    if response.status_code == 200:
        print("GOt Status of robot "+str(robot_name))
        data = response.json()
        print(str(data))
    else:
        print("Failed to get position. Error code:", response.status_code)


def test_navigate(robot_name, pose, map_name="L1", speed_limit=0.0, timeout=5.0):
    data = {}  # data fields: map_name, destination{}, speed_limit
    data['map_name'] = map_name
    data['destination'] = {'x': pose[0], 'y': pose[1], 'yaw': pose[2]}
    data['speed_limit'] = speed_limit

    response = requests.post(
        f'http://127.0.0.1:8000/box_bot/navigate/?robot_name={robot_name}',
        timeout=timeout,
        json=data)

    if response.status_code == 200:
        print("Sent Nav Goal to robot "+str(robot_name))
        data = response.json()
        print(str(data))
    else:
        print("Failed to navigate. Error code:", response.status_code)


def test_navigation_completed(robot_name):
    response = requests.get(
        f'http://127.0.0.1:8000/box_bot/status/?robot_name={robot_name}')

    result = False
    if response.status_code == 200:
        print("Got navigation_completed of robot "+str(robot_name))
        data = response.json()
        result = data["data"]["completed_nav_request"]
        print(str(result))
    else:
        print("Failed to get navigation_completed. Error code:",
              response.status_code)

    return result


def test_navigation_remaining_duration(robot_name):
    response = requests.get(
        f'http://127.0.0.1:8000/box_bot/status/?robot_name={robot_name}')

    if response.status_code == 200:
        print("Got navigation_remaining_duration of robot "+str(robot_name))
        data = response.json()
        print(str(data["data"]["destination_arrival_duration"]))
    else:
        print("Failed get navigation_remaining_duration. Error code:",
              response.status_code)


def test_start_process(robot_name, process, map_name="L1", timeout=5.0):
    data = {}  # data fields: map_name, destination{}, speed_limit
    data['map_name'] = map_name
    data['task'] = process

    response = requests.post(
        f'http://127.0.0.1:8000/box_bot/start_task/?robot_name={robot_name}',
        timeout=timeout,
        json=data)

    if response.status_code == 200:
        print("Sent Task "+str(process)+" to robot "+str(robot_name))
        data = response.json()
        print(str(data))
    else:
        print("Failed to start_process. Error code:", response.status_code)


def test_stop(robot_name, timeout=5.0):
    response = requests.get(
        f'http://127.0.0.1:8000/box_bot/stop_robot/?robot_name={robot_name}',
        timeout=timeout)

    if response.status_code == 200:
        print("Sent STOP to robot "+str(robot_name))
        data = response.json()
        print(str(data))
    else:
        print("Failed to STOP robot. Error code:", response.status_code)


def test_battery(robot_name):
    response = requests.get(
        f'http://127.0.0.1:8000/box_bot/status/?robot_name={robot_name}')

    if response.status_code == 200:
        print("Got battery of robot "+str(robot_name))
        data = response.json()
        print(str(data["data"]["battery"]))
    else:
        print("Failed get battery. Error code:",
              response.status_code)


def navigation_test():
    robot_list = ["box_bot_1",
                  "box_bot_2",
                  "box_bot_3"]
    process = "pick"

    pose_dict_1 = {"box_bot_1": [0.6, -0.75, -1.57],
                   "box_bot_2": [1.2, -0.75, -1.57],
                   "box_bot_3": [1.82, -0.75, -1.57]}

    pose_dict_2 = {"box_bot_1": [0.6, -1.9, -1.57],
                   "box_bot_2": [1.2, -1.9, -1.57],
                   "box_bot_3": [1.82, -1.9, -1.57]}

    pose_dict_list = [pose_dict_1, pose_dict_2]

    for pose_dict in pose_dict_list:
        print(">>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>")
        for robot_name in robot_list:
            print("### NAV #####"+str(robot_name)+"##### NAV #####")
            pose = pose_dict[robot_name]
            test_navigate(robot_name, pose)
            test_navigation_completed(robot_name)
            test_navigation_remaining_duration(robot_name)
            print("##################")

        completed_dict = {"box_bot_1": False,
                          "box_bot_2": False,
                          "box_bot_3": False}
        all_completed = all(value for value in completed_dict.values())

        while not all_completed:
            for robot_name in robot_list:
                result = test_navigation_completed(robot_name)
                completed_dict[robot_name] = result

            all_completed = all(value for value in completed_dict.values())
            print(str(completed_dict))
        print("<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<")


def nav_basic_test():

    robot_name = "box_bot_1"
    pose1 = [0.6, -0.75, -1.57]
    pose2 = [0.6, -1.9, 1.57]
    test_navigate(robot_name, pose1)

    completed = False

    while not completed:
        completed = test_navigation_completed(robot_name)
        print(str(completed))


def main():
    navigation_test()


if __name__ == '__main__':
    main()
