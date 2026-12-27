import { FilesetResolver, FaceDetector } from '/assets/mediapipe/vision_bundle.mjs';

let detector;
self.onmessage = async ({data}) => {
  try {
    if (data.type === 'init') {
      const files = await FilesetResolver.forVisionTasks('/assets/mediapipe/wasm', true);
      detector = await FaceDetector.createFromOptions(files, {
        baseOptions: {modelAssetPath:'/assets/face_detection_full_range_sparse.tflite', delegate:'CPU'},
        runningMode:'VIDEO', minDetectionConfidence:.65
      });
      self.postMessage({type:'ready'});
    } else {
      const {detections} = detector.detectForVideo(data.bitmap, data.time);
      // Keep the simulator's single-target input separate from the overlay.
      const boxes=detections.map(d=>d.boundingBox).filter(Boolean);
      self.postMessage({type:'frame',count:detections.length,boxes,
        box:detections.length===1 ? boxes[0]??null : null,time:data.time});
    }
  } catch (e) {
    self.postMessage({type:'error', message:e.message});
  } finally {
    data.bitmap?.close();
  }
};
