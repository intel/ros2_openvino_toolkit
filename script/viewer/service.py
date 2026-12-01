#!/usr/bin/env python
"""Client of the pipeline service of a running pipeline node"""
import sys

import rclpy
from pipe_tree import TreeNode
from openvino_msgs.srv import PipelineSrv


def get_version():
    """return the major version of the Python interpreter"""
    return sys.version_info.major


def get_mapping(pipeline):
    """return the outputs of every input of the pipeline connections"""
    map_dict = {}
    for connection in pipeline.connections:
        if connection.input not in map_dict:
            map_dict[connection.input] = []
        map_dict[connection.input].append(connection.output)

    return map_dict


def get_tree_by_map(parent, source, mapping):
    """add the nodes reachable from source below parent"""
    if source not in mapping:
        return parent
    for output in mapping[source]:
        child = parent.add_child(output)
        get_tree_by_map(child, output, mapping)
    return parent


def get_tree(parent, source, pipeline):
    """build the tree of a pipeline below parent, starting at source"""
    return get_tree_by_map(parent, source, get_mapping(pipeline))


def req_pipeline_service(cmd, value):
    """send a command for a pipeline and return the state of all pipelines"""
    while not cli.wait_for_service(timeout_sec=1.0):
        print('Wait for service...')
    req_msg = PipelineSrv.Request()
    req_msg.pipeline_request.cmd = cmd
    req_msg.pipeline_request.value = value
    future = cli.call_async(req_msg)
    rclpy.spin_until_future_complete(node, future)
    return future.result()


def usage():
    """return the command line usage"""
    return f"{sys.argv[0]} <cmd> <value>"


def main():
    """send the command given on the command line and print the pipelines"""
    if len(sys.argv) != 3:
        print(usage())
        sys.exit(1)
    cmd, value = sys.argv[1:]
    print(get_version())

    print(f"Requesting cmd:{cmd} with value:{value}")
    response = req_pipeline_service(cmd, value)

    for pipeline in response.pipelines:
        root = get_tree(TreeNode(pipeline.name), '', pipeline)
        root.dump()


rclpy.init(args=None)
node = rclpy.create_node('pipeline_client')
cli = node.create_client(PipelineSrv, '/openvino_toolkit/pipeline_service')


if __name__ == "__main__":
    main()
