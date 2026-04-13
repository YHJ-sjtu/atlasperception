
import os
import acl
import cv2
from PIL import Image, ImageDraw
from acl_manager import ensure_acl, release_acl
try:
    # 当被 pipeline.py 作为模块导入时执行
    from .model import CTPN, SVTR
except ImportError:
    # 当直接运行 python3 main.py 时执行
    from model import CTPN, SVTR


class OCRRecognizer:
    def __init__(self, model_path, device_id=0):
        self.device_id = device_id
        # 基于传入的路径推导其他模型路径
        model_dir = os.path.dirname(model_path) if model_path else 'models_om'
        self.det_model_path = os.path.join(model_dir, 'ctpn.om')
        self.rec_model_path = os.path.join(model_dir, 'svtr.om') 
        self.dict_path = 'ocr/ppocr_keys_v1.txt'
        self.context = None
        self.det_model = None
        self.rec_model = None
        
        self._init_acl()
        self._load_models()
    
    def _init_acl(self):
        ensure_acl(self.device_id)
        context, ret = acl.rt.create_context(self.device_id)
        if ret:
            raise RuntimeError(ret)
        self.context = context
    
    def _load_models(self):
        self.det_model = CTPN(model_path=self.det_model_path, device_id=self.device_id)
        self.rec_model = SVTR(model_path=self.rec_model_path, dict_path=self.dict_path, device_id=self.device_id)
    
    def recognize(self, img):
        """OCR识别函数，返回图像和识别结果"""
        if self.context:
            acl.rt.set_context(self.context)
        image_h, image_w = img.shape[:2]
        
        det_input_tensor = self.det_model.preprocess(img)
        output = self.det_model.infer(det_input_tensor)
        bboxes = self.det_model.postprocess(output)
        
        results = []
        output_img = img.copy()
        draw = ImageDraw.Draw(Image.fromarray(output_img))

        for bbox in bboxes:
            x1 = int(bbox[0] / self.det_model.model_width * image_w)
            y1 = int(bbox[1] / self.det_model.model_height * image_h)
            x2 = int(bbox[2] / self.det_model.model_width * image_w)
            y2 = int(bbox[3] / self.det_model.model_height * image_h)
            
            draw.line([(x1, y1), (x1, y2), (x2, y2), (x2, y1), (x1, y1)], fill='red', width=2)
            
            crop_img = img[y1:y2, x1:x2]
            rec_input_tensor = self.rec_model.preprocess(crop_img)
            rec_output = self.rec_model.infer(rec_input_tensor)
            text = self.rec_model.postprocess(rec_output)
            
            results.append({'bbox': [x1, y1, x2, y2], 'text': text})

        return Image.fromarray(output_img), results
    
    def __del__(self):
        """析构函数，清理资源"""
        if hasattr(self, 'det_model') and self.det_model:
            self.det_model.deinit()
        if hasattr(self, 'rec_model') and self.rec_model:
            self.rec_model.deinit()
        if hasattr(self, 'context') and self.context:
            acl.rt.destroy_context(self.context)
        release_acl()


def init_acl(device_id=0):
    ensure_acl(device_id)
    context, ret = acl.rt.create_context(device_id)
    if ret:
        raise RuntimeError(ret)
    return context

def deinit_acl(context, device_id=0):
    ret = acl.rt.destroy_context(context)
    if ret:
        raise RuntimeError(ret)
    release_acl()

def ocr_main(img, det_model_path, rec_model_path, dict_path, device_id=0):
    context = init_acl(device_id)
    
    det_model = CTPN(model_path=det_model_path, device_id=device_id)
    rec_model = SVTR(model_path=rec_model_path, dict_path=dict_path, device_id=device_id)
    
    image_h, image_w = img.shape[:2]
    
    det_input_tensor = det_model.preprocess(img)
    output = det_model.infer(det_input_tensor)
    bboxes = det_model.postprocess(output)
    
    results = []
    output_img = img.copy()
    draw = ImageDraw.Draw(Image.fromarray(output_img))

    for bbox in bboxes:
        x1 = int(bbox[0] / det_model.model_width * image_w)
        y1 = int(bbox[1] / det_model.model_height * image_h)
        x2 = int(bbox[2] / det_model.model_width * image_w)
        y2 = int(bbox[3] / det_model.model_height * image_h)
        
        draw.line([(x1, y1), (x1, y2), (x2, y2), (x2, y1), (x1, y1)], fill='red', width=2)
        
        crop_img = img[y1:y2, x1:x2]
        rec_input_tensor = rec_model.preprocess(crop_img)
        rec_output = rec_model.infer(rec_input_tensor)
        text = rec_model.postprocess(rec_output)
        
        results.append({'bbox': [x1, y1, x2, y2], 'text': text})

    det_model.deinit()
    rec_model.deinit()
    deinit_acl(context, device_id)
    
    return Image.fromarray(output_img), results

if __name__ == '__main__':
    img_path = 'assets/test.jpg'
    det_model_path = '../models_om/ctpn.om'
    rec_model_path = '../models_om/svtr.om'
    dict_path = 'ppocr_keys_v1.txt'
    
    img = cv2.imread(img_path)
    
    if img is not None:
        output_img, results = ocr_main(img, det_model_path, rec_model_path, dict_path)
        output_img.save('assets/output.jpg')
        print("OCR results:")
        print(results)
    else:
        print(f"Error: Could not read image from {img_path}")

