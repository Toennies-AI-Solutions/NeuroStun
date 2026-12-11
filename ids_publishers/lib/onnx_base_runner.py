import onnxruntime as ort


ort.preload_dlls()


class OnnxBaseRunner:
    """Base class for ONNX Runtime models.

    Handles session creation, metadata reading and I/O name lookup.
    Subclasses implement model specific pre- and postprocessing.

    """

    def __init__(self, model_path, device="auto"):
        """Create the session and read the model metadata.

        model_path
            path to the .onnx file
        device
            'auto', 'cuda', 'tensorrt' or 'cpu'

        """
        self._model_path = model_path
        self._session = self.create_session(model_path, device)
        self._input_name = self._session.get_inputs()[0].name
        self._input_shape = self._session.get_inputs()[0].shape
        self._output_names = [o.name for o in self._session.get_outputs()]
        self._metadata = self._read_metadata()

    @staticmethod
    def create_session(model_path, device):
        """Create an ONNX Runtime session with the best providers.

        model_path
            path to the .onnx file
        device
            'auto', 'cuda', 'tensorrt' or 'cpu'

        return
            onnxruntime.InferenceSession

        """
        available = ort.get_available_providers()

        if device == "cpu":
            wanted = ["CPUExecutionProvider"]
        elif device == "cuda":
            wanted = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        else:
            wanted = [
                "TensorrtExecutionProvider",
                "CUDAExecutionProvider",
                "CPUExecutionProvider",
            ]
            if device == "tensorrt":
                pass

        providers = [p for p in wanted if p in available]
        if not providers:
            providers = ["CPUExecutionProvider"]

        opts = ort.SessionOptions()
        opts.graph_optimization_level = (
            ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        )
        session = ort.InferenceSession(
            model_path, sess_options=opts, providers=providers
        )
        print("Providers:", session.get_providers())
        return session

    def _read_metadata(self):
        """Read the custom metadata stored in the ONNX model.

        return
            dict with string keys and string values, empty if the
            model has no metadata

        """
        meta = self.session.get_modelmeta()
        return dict(meta.custom_metadata_map or {})

    def run(self, blob):
        """Run the network on a preprocessed input blob.

        blob
            array matching the input shape of the model

        return
            list of output arrays, one per model output

        """
        return self.session.run(self.output_names, {self.input_name: blob})

    @property
    def model_path(self):
        return self._model_path

    @property
    def session(self):
        return self._session

    @property
    def input_name(self):
        return self._input_name

    @property
    def output_names(self):
        return self._output_names

    @property
    def input_shape(self):
        return self._input_shape

    @property
    def metadata(self):
        return self._metadata
