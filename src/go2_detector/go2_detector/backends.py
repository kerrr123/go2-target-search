"""检测后端抽象。

为什么要有这一层
----------------
下游只吃 `go2_interfaces/Target`，不关心检测是怎么算出来的。所以把「检测」
关进这个接口里，换实现时上游/下游都不用动：

    detect(bgr) -> [(x1, y1, x2, y2, label, score), ...]

已实现：ultralytics (PyTorch/CPU)
预留  ：onnxruntime / TensorRT（同样实现 detect 即可）
"""


class Backend(object):
    name = 'base'

    def detect(self, bgr):
        raise NotImplementedError

    def set_classes(self, classes):
        """运行时替换词表（语音/键盘指令会调用它）。"""
        raise NotImplementedError

    def close(self):
        pass


class UltralyticsBackend(Backend):
    """YOLO-World via ultralytics。需要 torch，CPU 上一帧约 2–3 s。"""

    name = 'ultralytics'

    def __init__(self, weights, classes, conf=0.2, imgsz=416):
        from ultralytics import YOLOWorld

        self.conf = float(conf)
        self.imgsz = int(imgsz)
        self.model = YOLOWorld(weights)
        self.model.set_classes(list(classes))
        self.classes = list(classes)

    def detect(self, bgr):
        kw = {'conf': self.conf, 'verbose': False}
        if self.imgsz > 0:
            kw['imgsz'] = self.imgsz
        res = self.model(bgr, **kw)[0]
        out = []
        for b, c, s in zip(res.boxes.xyxy, res.boxes.cls, res.boxes.conf):
            x1, y1, x2, y2 = [float(v) for v in b.tolist()]
            out.append((x1, y1, x2, y2, str(res.names[int(c)]), float(s)))
        return out

    def set_classes(self, classes):
        """运行时替换词表（不用重启节点）。

        YOLO-World 的 set_classes 会重算 CLIP 文本嵌入，耗时几十毫秒，
        所以只在词表真的变化时调用。
        """
        classes = [c.strip() for c in classes if c.strip()]
        if not classes:
            return
        self.model.set_classes(classes)
        self.classes = list(classes)


class OnnxBackend(Backend):
    """占位：ONNX/TensorRT 后端。

    实现要点（等真正做的时候）：
      - letterbox 到模型输入尺寸，记录 scale/pad
      - 输出解码 + NMS（numpy）
      - 框坐标按 scale/pad 反映射回原图
      - 类别名来自导出时固定下来的词表（YOLO-World 导出后词表就固化了）
    """

    name = 'onnx'

    def __init__(self, *args, **kwargs):
        raise NotImplementedError(
            'ONNX/TensorRT 后端尚未实现；先用 backend:=ultralytics')


BACKENDS = {
    'ultralytics': UltralyticsBackend,
    'onnx': OnnxBackend,
}


def make_backend(name, **kwargs):
    key = str(name).strip().lower()
    if key not in BACKENDS:
        raise ValueError('unknown backend %r (choose from %s)'
                         % (name, sorted(BACKENDS)))
    return BACKENDS[key](**kwargs)
