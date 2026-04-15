import sys
import os

# Add parent directory to path to find acllite_utils
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
acllite_path = "/usr/local/Ascend/thirdpart/aarch64/acllite"
if acllite_path not in sys.path:
    sys.path.append(acllite_path)
import cv2
import numpy as np
import acl
from acl_manager import ensure_acl, release_acl
import acllite_utils as utils
from acllite_model import AclLiteModel

class HDREnhancer:
    def __init__(self, model_path, device_id=0):
        self.device_id = device_id
        self.model_path = model_path
        self.model = None
        self.context = None
        self.stream = None
        self.input_h = 512
        self.input_w = 512
        
        ensure_acl(self.device_id)
        self.context, ret = acl.rt.create_context(self.device_id)
        utils.check_ret("acl.rt.create_context", ret)
        self.stream, ret = acl.rt.create_stream()
        utils.check_ret("acl.rt.create_stream", ret)
        
        self.model = AclLiteModel(self.model_path)

    def _preprocess(self, img):
        BGR = img.astype(np.float32)
        BGR = BGR / 255.0
        BGR = cv2.resize(BGR, (self.input_h, self.input_w))
        RGB = cv2.cvtColor(BGR, cv2.COLOR_BGR2RGB)
        return RGB

    def _postprocess(self, result_list, original_shape):
        o_h, o_w = original_shape
        data = result_list[0].reshape(self.input_h, self.input_w, 3)
        output = (cv2.resize(data, (o_w, o_h)) * 255.0).clip(0, 255).astype(np.uint8)
        output_img = cv2.cvtColor(output, cv2.COLOR_RGB2BGR)
        return output_img

    def enhance(self, img):
        if self.context:
            acl.rt.set_context(self.context)
        original_shape = img.shape[:2]
        preprocessed_img = self._preprocess(img)
        result_list = self.model.execute([preprocessed_img,])
        if result_list is None:
            return img
        enhanced_img = self._postprocess(result_list, original_shape)
        return enhanced_img

    def __del__(self):
        if self.stream:
            acl.rt.destroy_stream(self.stream)
        if self.context:
            acl.rt.destroy_context(self.context)
        release_acl()

def hdr_enhance_main(img, enhancer):
    """
    Enhances an image using HDR.

    Args:
        img: The input image (numpy array).
        enhancer: An initialized HDREnhancer instance.

    Returns:
        The enhanced image.
    """
    # Preprocess, Inference, Postprocess
    enhanced_img = enhancer.enhance(img)
    return enhanced_img

if __name__ == '__main__':
    img_path = 'assets/test.jpg'
    model_path = '../models_om/image_HDR_enhance.om'
    
    img = cv2.imread(img_path)
    
    if img is not None:
        # Initialize enhancer object (was passing model_path string previously)
        enhancer = HDREnhancer(model_path)
        try:
            enhanced_img = hdr_enhance_main(img, enhancer)
            cv2.imwrite('assets/output.jpg', enhanced_img)
            print("HDR enhancement complete. Output saved to assets/output.jpg")
        finally:
            # Ensure resources are released promptly
            try:
                del enhancer
            except Exception:
                pass
    else:
        print(f"Error: Could not read image from {img_path}")
