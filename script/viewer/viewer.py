"""Qt viewer showing and controlling the pipelines of a running pipeline node"""
import sys

from PyQt5.QtWidgets import QWidget, QDesktopWidget, QApplication, QPushButton, QLabel
from pipe_tree import TreeNode
from service import req_pipeline_service, get_tree


class PipelineWidget:
    """Name label and run, pause and stop buttons of one pipeline"""

    def __init__(self, convas, name, x, y):
        self.name = name
        self.convas = convas
        self.name_label = QLabel(self.name, convas)
        self.name_label.move(x, y)
        self.run_btn = QPushButton('run pipeline     ', convas)
        self.run_btn.move(x, y+20)
        self.run_btn.clicked.connect(lambda: self.on_click(self.run_btn))

        self.pause_btn = QPushButton('pause pipeline', convas)

        self.pause_btn.move(x, y+50)
        self.pause_btn.clicked.connect(lambda: self.on_click(self.pause_btn))

        self.stop_btn = QPushButton('stop pipeline   ', convas)
        self.stop_btn.move(x, y+80)
        self.stop_btn.clicked.connect(lambda: self.on_click(self.stop_btn))

        self.refresh()

    def on_click(self, whichbtn):
        """request the pipeline state of the clicked button"""
        if whichbtn == self.run_btn:
            req_pipeline_service("RUN_PIPELINE", self.name)
        elif whichbtn == self.pause_btn:
            req_pipeline_service("PAUSE_PIPELINE", self.name)
        elif whichbtn == self.stop_btn:
            req_pipeline_service("STOP_PIPELINE", self.name)
        self.refresh()

    def refresh(self):
        """enable the buttons for the current pipeline state and redraw"""
        response = req_pipeline_service("GET_PIPELINE", "")
        self.convas.response = response
        for pipeline in response.pipelines:
            if self.name == pipeline.name:
                if pipeline.running_status == '1':
                    self.run_btn.setEnabled(False)
                    self.pause_btn.setEnabled(False)
                    self.stop_btn.setEnabled(False)
                elif pipeline.running_status == '2':
                    self.run_btn.setEnabled(False)
                    self.pause_btn.setEnabled(True)
                    self.stop_btn.setEnabled(True)
                elif pipeline.running_status == '3':
                    self.run_btn.setEnabled(True)
                    self.pause_btn.setEnabled(False)
                    self.stop_btn.setEnabled(True)
        self.convas.update()


class Window(QWidget):
    """Window drawing the tree and the buttons of every pipeline"""

    def __init__(self, window_width=1000, window_height=800):
        super().__init__()
        self.window_width = window_width
        self.window_height = window_height

        self.init_window()

        self.show()

    def init_window(self):
        """size the window for the pipelines and add their buttons"""
        # set window param
        print('Waiting for pipeline service...')
        self.response = req_pipeline_service("GET_PIPELINE", "")
        self.window_height = len(self.response.pipelines) * 200
        self.resize(self.window_width, self.window_height)
        self.center()
        self.setWindowTitle('Pipeline Viewer')

        for index, pipeline in enumerate(self.response.pipelines):
            PipelineWidget(self, pipeline.name, 10, self.pipeline_y(index))

    def pipeline_y(self, index):
        """return the vertical pixel position of a pipeline"""
        return index * self.window_height // (len(self.response.pipelines) + 1) + 30

    def paintEvent(self, _event):
        """draw the tree of every pipeline"""
        for index, pipeline in enumerate(self.response.pipelines):
            pipe_root = get_tree(TreeNode('root'), '', pipeline)
            pipe_root.dump_graphics(self, pipeline.running_status, 10, self.pipeline_y(index))

    def center(self):
        """move the window to the centre of the screen"""
        qr = self.frameGeometry()

        cp = QDesktopWidget().availableGeometry().center()

        qr.moveCenter(cp)
        self.move(qr.topLeft())


if __name__ == '__main__':

    app = QApplication(sys.argv)
    ex = Window()
    sys.exit(app.exec_())
