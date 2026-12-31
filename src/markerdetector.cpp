/*****************************
Copyright 2011 Rafael Muñoz Salinas. All rights reserved.

Redistribution and use in source and binary forms, with or without modification, are
permitted provided that the following conditions are met:

   1. Redistributions of source code must retain the above copyright notice, this list of
      conditions and the following disclaimer.

   2. Redistributions in binary form must reproduce the above copyright notice, this list
      of conditions and the following disclaimer in the documentation and/or other materials
      provided with the distribution.

THIS SOFTWARE IS PROVIDED BY Rafael Muñoz Salinas ''AS IS'' AND ANY EXPRESS OR IMPLIED
WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL Rafael Muñoz Salinas OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

The views and conclusions contained in the software and documentation are those of the
authors and should not be interpreted as representing official policies, either expressed
or implied, of Rafael Muñoz Salinas.
********************************/
#include "markerdetector.h"
#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/imgproc.hpp>
#if __has_include(<opencv2/calib3d.hpp>)
#   include <opencv2/calib3d.hpp>
#else
#   include <opencv2/calib.hpp>
#endif
#include <climits>
#include <cstdint>
#include "arucofidmarkers.h"
#include "adaptivethreshold.hpp"
#include "contours.hpp"
#include "subpixelcorner.h"
using namespace std;
using namespace cv;

namespace aruco
{

struct MarkerDetector::MarkerCandidate
{
    cv::Point2f corners[4];
    Contour contour;
    bool isIdentified=false;
};

struct MarkerDetector::Buffers
{
    AdaptiveThreshold adaptiveThreshold;
    //A color input converted to gray
    cv::Mat convertedInput;
    //One row whose first pixels are the member variable thres
    cv::Mat thresPixels;
    cv::Mat canonicalMarker;
    ContourFinder contourFinder;
    std::vector<cv::Range> polygonStack;
    std::vector<cv::Point> approxCurve;
    std::vector<MarkerCandidate> candidates;
    std::vector<unsigned char> toRemove;
    //Markers whose storage the next results take over
    std::vector<Marker> spareMarkers;
};

//More than an image is expected to show. The rest is freed.
static constexpr size_t maxSpareMarkers=256;

//Moves the elements that stay to the front, in the same order, and returns how many there are.
template<typename T>
static size_t moveRemovedToEnd ( vector<T> &v,const vector<unsigned char> &toRemove )
{
    size_t numKept=0;
    for ( size_t i=0;i<v.size();i++ )
        if ( !toRemove[i] )
        {
            if ( numKept!=i )
                std::swap ( v[numKept],v[i] );
            numKept++;
        }
    return numKept;
}

/************************************
 *
 *
 *
 *
 ************************************/
MarkerDetector::MarkerDetector() : _buffers(new Buffers)
{
    _doErosion=false;
    _enableCylinderWarp=false;
    _thresMethod=ADPT_THRES;
    _thresParam1=_thresParam2=7;
    _cornerMethod=LINES;
    _markerWarpSize=56;
    _speed=0;
    markerIdDetector_ptrfunc=aruco::FiducidalMarkers::detect;
    pyrdown_level=0; // no image reduction
    _minSize=0.04;
    _maxSize=0.5;
}
/************************************
 *
 *
 *
 *
 ************************************/

MarkerDetector::~MarkerDetector()
{

}

/************************************
 *
 *
 *
 *
 ************************************/
void MarkerDetector::setDesiredSpeed ( int val )
{
    if ( val<0 ) val=0;
    else if ( val>3 ) val=2;

    _speed=val;
    switch ( _speed )
    {

    case 0:
        _markerWarpSize=56;
        _cornerMethod=SUBPIX;
        _doErosion=true;
        break;

    case 1:
    case 2:
        _markerWarpSize=28;
        _cornerMethod=NONE;
        break;
    };
}

/************************************
 *
 *
 *
 *
 ************************************/
void MarkerDetector::detect ( const  cv::Mat &input,std::vector<Marker> &detectedMarkers, CameraParameters camParams ,float markerSizeMeters ,bool setYPerperdicular)
{
    detect ( input, detectedMarkers,camParams.CameraMatrix ,camParams.Distorsion,  markerSizeMeters ,setYPerperdicular);
}


/************************************
 *
 * Main detection function. Performs all steps
 *
 *
 ************************************/
void MarkerDetector::detect ( const  cv::Mat &input,vector<Marker> &detectedMarkers,Mat camMatrix ,Mat distCoeff ,float markerSizeMeters ,bool setYPerperdicular)
{


    //it must be a 3 channel image
    if ( input.type() ==CV_8UC3 )
    {
        //not into grey, which can still point at the pixels of an earlier gray input that the caller has freed
        cv::cvtColor ( input,_buffers->convertedInput,cv::COLOR_BGR2GRAY );
        grey=_buffers->convertedInput;
    }
    else
        grey=input;


//     cv::cvtColor(grey,_ssImC ,CV_GRAY2BGR); //DELETE

    //clear input data
    vector<Marker>& spareMarkers=_buffers->spareMarkers;
    auto clearMarkersFrom=[&] ( size_t first )
    {
        for ( size_t i=first;i<detectedMarkers.size() && spareMarkers.size() <maxSpareMarkers;i++ )
            spareMarkers.push_back ( std::move ( detectedMarkers[i] ) );
        detectedMarkers.erase ( detectedMarkers.begin() +first,detectedMarkers.end() );
    };
    clearMarkersFrom ( 0 );


    cv::Mat imgToBeThresHolded=grey;
    double ThresParam1=_thresParam1,ThresParam2=_thresParam2;
    //Must the image be downsampled before continue processing?
    if ( pyrdown_level!=0 )
    {
        reduced=grey;
        for ( int i=0;i<pyrdown_level;i++ )
        {
            cv::Mat tmp;
            cv::pyrDown ( reduced,tmp );
            reduced=tmp;
        }
        int red_den=pow ( 2.0f,pyrdown_level );
        imgToBeThresHolded=reduced;
        ThresParam1/=float ( red_den );
        ThresParam2/=float ( red_den );
    }

    //the size changes with the caller's region of interest, so keep the largest allocation
    if ( imgToBeThresHolded.type() ==CV_8UC1 && !imgToBeThresHolded.empty() )
    {
        Mat& pixels=_buffers->thresPixels;
        const int numPixels=imgToBeThresHolded.rows*imgToBeThresHolded.cols;
        if ( pixels.cols<numPixels )
            pixels.create ( 1,numPixels,CV_8UC1 );
        thres=pixels.colRange ( 0,numPixels ).reshape ( 1,imgToBeThresHolded.rows );
    }

    ///Do threshold the image and detect contours
    thresHold ( _thresMethod,imgToBeThresHolded,thres,ThresParam1,ThresParam2 );
    //an erosion might be required to detect chessboard like boards
    if ( _doErosion )
    {
        //without BORDER_ISOLATED, erode() reads the pixels an earlier, larger image left past the edges of thres
        erode ( thres,thres2,cv::Mat(),cv::Point ( -1,-1 ),1,cv::BORDER_CONSTANT|cv::BORDER_ISOLATED );
        thres2.copyTo(thres); //vs thres=thres2;
    }
    //find all rectangles in the thresholdes image
    vector<MarkerCandidate >& MarkerCanditates=_buffers->candidates;
    detectRectangles ( thres,MarkerCanditates );
    //if the image has been downsampled, then calcualte the location of the corners in the original image
    if ( pyrdown_level!=0 )
    {
        float red_den=pow ( 2.0f,pyrdown_level );
        float offInc= ( ( pyrdown_level/2. )-0.5 );
        for ( unsigned int i=0;i<MarkerCanditates.size();i++ ) {
            for ( int c=0;c<4;c++ )
            {
                Point2f& corner=MarkerCanditates[i].corners[c];
                corner.x=corner.x*red_den+offInc;
                corner.y=corner.y*red_den+offInc;
            }
            //do the same with the the contour points
            Point* points=_buffers->contourFinder.points.data() +MarkerCanditates[i].contour.offset;
            for ( int c=0;c<MarkerCanditates[i].contour.size;c++ )
            {
                points[c].x=points[c].x*red_den+offInc;
                points[c].y=points[c].y*red_den+offInc;
            }
        }
    }

    ///identify the markers
    for ( unsigned int i=0;i<MarkerCanditates.size();i++ )
    {
        //Find proyective homography
        Mat& canonicalMarker=_buffers->canonicalMarker;
        bool resW=false;
        if (_enableCylinderWarp)
            resW=warp_cylinder( grey,canonicalMarker,Size ( _markerWarpSize,_markerWarpSize ),MarkerCanditates[i] );
        else  resW=warp ( grey,canonicalMarker,Size ( _markerWarpSize,_markerWarpSize ),MarkerCanditates[i].corners );
        if (resW) {
            int nRotations;
            int id= ( *markerIdDetector_ptrfunc ) ( canonicalMarker,nRotations );
            if ( id!=-1 )
            {
                if(_cornerMethod==LINES) refineCandidateLines( MarkerCanditates[i] ); // make LINES refinement before lose contour points
                MarkerCanditates[i].isIdentified=true;
                if ( spareMarkers.empty() )
                    detectedMarkers.emplace_back();
                else
                {
                    detectedMarkers.push_back ( std::move ( spareMarkers.back() ) );
                    spareMarkers.pop_back();
                }
                Marker& marker=detectedMarkers.back();
                marker.assign ( MarkerCanditates[i].corners,MarkerCanditates[i].corners+4 );
                marker.id=id;
                marker.ssize=-1;
                marker.Rvec.release();
                marker.Tvec.release();
                //sort the points so that they are always in the same order no matter the camera orientation
                std::rotate ( marker.begin(),marker.begin() +4-nRotations,marker.end() );
            }
        }

    }


    ///refine the corner location if desired
    if ( detectedMarkers.size() >0 && _cornerMethod!=NONE && _cornerMethod!=LINES )
    {
        vector<Point2f> Corners;
        for ( unsigned int i=0;i<detectedMarkers.size();i++ )
            for ( int c=0;c<4;c++ )
                Corners.push_back ( detectedMarkers[i][c] );

        if ( _cornerMethod==HARRIS )
            findBestCornerInRegion_harris ( grey, Corners,7 );
        else if ( _cornerMethod==SUBPIX )
            cornerSubPix ( grey, Corners,cv::Size ( 5,5 ), cv::Size ( -1,-1 )   ,cv::TermCriteria ( cv::TermCriteria::MAX_ITER|cv::TermCriteria::EPS,3,0.05 ) );

        //copy back
        for ( unsigned int i=0;i<detectedMarkers.size();i++ )
            for ( int c=0;c<4;c++ )     detectedMarkers[i][c]=Corners[i*4+c];
    }
    //sort by id
    std::sort ( detectedMarkers.begin(),detectedMarkers.end() );
    //there might be still the case that a marker is detected twice because of the double border indicated earlier,
    //detect and remove these cases
    vector<unsigned char>& toRemove=_buffers->toRemove;
    toRemove.assign ( detectedMarkers.size(),false );
    for ( int i=0;i<int ( detectedMarkers.size() )-1;i++ )
    {
        if ( detectedMarkers[i].id==detectedMarkers[i+1].id && !toRemove[i+1] )
        {
            //deletes the one with smaller perimeter
            if ( perimeter ( detectedMarkers[i] ) >perimeter ( detectedMarkers[i+1] ) ) toRemove[i+1]=true;
            else toRemove[i]=true;
        }
    }
    //remove the markers marker
    clearMarkersFrom ( moveRemovedToEnd ( detectedMarkers, toRemove ) );

    ///detect the position of detected markers if desired
    if ( camMatrix.rows!=0  && markerSizeMeters>0 )
    {
        for ( unsigned int i=0;i<detectedMarkers.size();i++ )
            detectedMarkers[i].calculateExtrinsics ( markerSizeMeters,camMatrix,distCoeff,setYPerperdicular );
    }
}


/************************************
 *
 * Crucial step. Detects the rectangular regions of the thresholded image
 *
 *
 ************************************/
void  MarkerDetector::detectRectangles ( const cv::Mat &thres,vector<std::vector<cv::Point2f> > &MarkerCanditates )
{
    vector<MarkerCandidate>  candidates;
    detectRectangles(thres,candidates);
    //create the output
    MarkerCanditates.resize(candidates.size());
    for (size_t i=0;i<MarkerCanditates.size();i++)
        MarkerCanditates[i].assign(candidates[i].corners,candidates[i].corners+4);
}

void MarkerDetector::detectRectangles(const cv::Mat &thresImg,vector<MarkerCandidate> & MarkerCanditates)
{
    MarkerCanditates.clear();
    //calcualte the min_max contour sizes
    int minSize=_minSize*std::max(thresImg.cols,thresImg.rows)*4;
    int maxSize=_maxSize*std::max(thresImg.cols,thresImg.rows)*4;
    ContourFinder& finder=_buffers->contourFinder;
    finder.find ( thresImg,minSize,maxSize );
    vector<Point>& approxCurve=_buffers->approxCurve;
    ///for each contour, analyze if it is a paralelepiped likely to be the marker

    for ( const Contour& contour : finder.contours )
    {
        Point* contourPoints=finder.points.data() +contour.offset;
        //approximate to a poligon
        approximatePolygon ( contourPoints,contour.size,double ( contour.size ) *0.05,_buffers->polygonStack,approxCurve );
        //check that the poligon has 4 points and is convex
        if ( approxCurve.size() !=4 || !isContourConvex ( Mat ( approxCurve ) ) )
            continue;

        //ensure that the distance between consecutive points is large enough
        float minDist=1e10;
        for ( int j=0;j<4;j++ )
        {
            const Point side=approxCurve[j]-approxCurve[ ( j+1 ) %4];
            const float d=std::sqrt ( ( float ) side.x*side.x+side.y*side.y );
            if ( d<minDist )
                minDist=d;
        }
        if ( minDist<=10 )
            continue;

        MarkerCandidate candidate;
        candidate.contour=contour;
        for ( int j=0;j<4;j++ )
            candidate.corners[j]=Point2f ( approxCurve[j].x,approxCurve[j].y );

        ///sort the points in anti-clockwise order
        //trace a line between the first and second point.
        //if the thrid point is at the right side, then the points are anti-clockwise
        const Point2d first=candidate.corners[1]-candidate.corners[0],second=candidate.corners[2]-candidate.corners[0];
        if ( first.cross ( second ) <0 )
        {
            swap ( candidate.corners[1],candidate.corners[3] );
            //warp_cylinder() needs the contour points in the same order as the corners
            if ( _enableCylinderWarp )
                reverse ( contourPoints,contourPoints+contour.size );
        }
        MarkerCanditates.push_back ( candidate );
    }

    /// remove these elements whise corners are too close to each other
    vector<unsigned char>& toRemove=_buffers->toRemove;
    toRemove.assign ( MarkerCanditates.size(),false );
    for ( unsigned int i=0;i<MarkerCanditates.size();i++ )
    {
        const Point2f* a=MarkerCanditates[i].corners;
        //calculate the average distance of each corner to the nearest corner of the other marker candidate
        for ( unsigned int j=i+1;j<MarkerCanditates.size();j++ )
        {
            const Point2f* b=MarkerCanditates[j].corners;
            float dist=0;
            for ( int c=0;c<4;c++ )
                dist+= sqrt ( ( a[c].x-b[c].x ) * ( a[c].x-b[c].x ) + ( a[c].y-b[c].y ) * ( a[c].y-b[c].y ) );
            dist/=4;
            //if distance is too small, remove the element of the pair with smaller perimeter
            if ( dist< 10 )
                toRemove[perimeter ( a,4 ) >perimeter ( b,4 ) ? j : i]=true;
        }
    }
    MarkerCanditates.resize ( moveRemovedToEnd ( MarkerCanditates,toRemove ) );
}

const vector<std::vector<cv::Point2f> > &MarkerDetector::getCandidates()
{
    _candidates.clear();
    for ( const MarkerCandidate& candidate : _buffers->candidates )
        if ( !candidate.isIdentified )
            _candidates.emplace_back ( candidate.corners,candidate.corners+4 );
    return _candidates;
}

/************************************
 *
 *
 *
 *
 ************************************/
void MarkerDetector::thresHold ( int method,const Mat &grey,Mat &out,double param1,double param2 )
{

    if (param1==-1) param1=_thresParam1;
    if (param2==-1) param2=_thresParam2;

    if ( grey.type() !=CV_8UC1 ) return;
    switch ( method )
    {
    case FIXED_THRES:
        cv::threshold ( grey, out, param1,255, cv::THRESH_BINARY_INV|cv::THRESH_OTSU );
        break;
    case ADPT_THRES://currently, this is the best method
//ensure that _thresParam1%2==1
        if ( param1<3 ) param1=3;
        else if ( ( ( int ) param1 ) %2 !=1 ) param1= ( int ) ( param1+1 );

        _buffers->adaptiveThreshold.apply ( grey,out,( int ) param1,param2 );
        break;
    case CANNY:
    {
        //this should be the best method, and generally it is.
        //However, some times there are small holes in the marker contour that makes
        //the contour detector not to find it properly
        //if there is a missing pixel
        std::vector<std::vector<cv::Point> > contours;
        cv::Canny ( grey, out, param1, param2, 5, true );
        cv::findContours(out, contours, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
        cv::drawContours(out, contours, -1, cv::Scalar(255, 255, 255), 2, cv::LINE_4);
        //I've tried a closing but it add many more points that some
        //times makes this even worse
// 			  Mat aux;
// 			  cv::morphologyEx(thres,aux,MORPH_CLOSE,Mat());
// 			  out=aux;
    }
    break;
    }
}
/************************************
 *
 *
 *
 *
 ************************************/
bool MarkerDetector::warp ( Mat &in,Mat &out,Size size, vector<Point2f> points )
{

    if ( points.size() !=4 ) return false;
    const Point2f corners[4]={points[0],points[1],points[2],points[3]};
    return warp ( in,out,size,corners );
}

bool MarkerDetector::warp ( const Mat &in,Mat &out,Size size,const Point2f ( &points ) [4] )
{
    if ( in.type() !=CV_8UC1 || in.data==out.data || size.width<2 || size.height<2 )
    {
        const Point2f pointsRes[4]={Point2f ( 0,0 ),Point2f ( size.width-1,0 ),Point2f ( size.width-1,size.height-1 ),Point2f ( 0,size.height-1 ) };
        cv::warpPerspective ( in,out,getPerspectiveTransform ( points,pointsRes ),size,cv::INTER_NEAREST );
        return true;
    }

    //the unit square's homography. P. Heckbert, "Fundamentals of Texture Mapping and Image Warping", 1989
    const Point2d p0=points[0],p1=points[1],p2=points[2],p3=points[3];
    const Point2d d1=p1-p2,d2=p3-p2,s=p0-p1+p2-p3;
    const double determinant=d1.cross ( d2 );
    if ( determinant==0 )
        return false;
    const double g=s.cross ( d2 ) /determinant,h=d1.cross ( s ) /determinant;
    const Point2d xAxis= ( p1-p0+g*p1 ) / ( size.width-1. ),yAxis= ( p3-p0+h*p3 ) / ( size.height-1. );
    const double wx=g/ ( size.width-1. ),wy=h/ ( size.height-1. );

    out.create ( size,CV_8UC1 );
    for ( int y=0;y<size.height;y++ )
    {
        uchar* const row=out.ptr ( y );
        const Point2d first=p0+y*yAxis;
        const double firstW=1+y*wy;
        for ( int x=0;x<size.width;x++ )
        {
            const double scale=1/ ( firstW+x*wx ),inX= ( first.x+x*xAxis.x ) *scale,inY= ( first.y+x*xAxis.y ) *scale;
            row[x]=0;
            //converting a double outside int's range is undefined
            if ( inX>=-1 && inX<=in.cols && inY>=-1 && inY<=in.rows )
            {
                const int column=cvRound ( inX ),line=cvRound ( inY );
                if ( column>=0 && column<in.cols && line>=0 && line<in.rows )
                    row[x]=in.ptr ( line ) [column];
            }
        }
    }
    return true;
}

void findCornerPointsInContour(const vector<cv::Point2f>& points,const vector<cv::Point> &contour,vector<int> &idxs)
{
    assert(points.size()==4);
    int idxSegments[4]={-1,-1,-1,-1};
    //the first point coincides with one
    cv::Point points2i[4];
    for (int i=0;i<4;i++) {
        points2i[i].x=points[i].x;
        points2i[i].y=points[i].y;
    }

    for (size_t i=0;i<contour.size();i++) {
        if (idxSegments[0]==-1)
            if (contour[i]==points2i[0]) idxSegments[0]=i;
        if (idxSegments[1]==-1)
            if (contour[i]==points2i[1]) idxSegments[1]=i;
        if (idxSegments[2]==-1)
            if (contour[i]==points2i[2]) idxSegments[2]=i;
        if (idxSegments[3]==-1)
            if (contour[i]==points2i[3]) idxSegments[3]=i;
    }
    idxs.resize(4);
    for (int i=0;i<4;i++) idxs[i]=idxSegments[i];
}

int findDeformedSidesIdx(const vector<cv::Point> &contour,const vector<int> &idxSegments)
{
    float distSum[4]={0,0,0,0};
    cv::Scalar colors[4]={cv::Scalar(0,0,255),cv::Scalar(255,0,0),cv::Scalar(0,255,0),cv::Scalar(111,111,0)};

    for (int i=0;i<3;i++) {
        cv::Point p1=contour[ idxSegments[i]];
        cv::Point p2=contour[ idxSegments[i+1]];
        float inv_den=1./ sqrt(float(( p2.x-p1.x)*(p2.x-p1.x)+ (p2.y-p1.y)*(p2.y-p1.y)));
        //   d=|v^^·r|=(|(x_2-x_1)(y_1-y_0)-(x_1-x_0)(y_2-y_1)|)/(sqrt((x_2-x_1)^2+(y_2-y_1)^2)).
//         cerr<<"POSS="<<idxSegments[i]<<" "<<idxSegments[i+1]<<endl;
        for (size_t j=idxSegments[i];j<idxSegments[i+1];j++) {
            float dist=std::fabs( float(  (p2.x-p1.x)*(p1.y-contour[j].y)-  (p1.x-contour[j].x)*(p2.y-p1.y)) )*inv_den;
            distSum[i]+=dist;
//             cerr<< dist<<" ";
//             cv::rectangle(_ssImC,contour[j],contour[j],colors[i],-1);
        }
        distSum[i]/=float(idxSegments[i+1]-idxSegments[i]);
//         cout<<endl<<endl;
    }


    //for the last one
    cv::Point p1=contour[ idxSegments[0]];
    cv::Point p2=contour[ idxSegments[3]];
    float inv_den=1./ std::sqrt(float(( p2.x-p1.x)*(p2.x-p1.x)+ (p2.y-p1.y)*(p2.y-p1.y)));
    //   d=|v^^·r|=(|(x_2-x_1)(y_1-y_0)-(x_1-x_0)(y_2-y_1)|)/(sqrt((x_2-x_1)^2+(y_2-y_1)^2)).
    for (size_t j=0;j<idxSegments[0];j++)
        distSum[3]+=std::fabs(   float((p2.x-p1.x)*(p1.y-contour[j].y)-  (p1.x-contour[j].x)*(p2.y-p1.y)))*inv_den;
    for (size_t j=idxSegments[3];j<contour.size();j++)
        distSum[3]+=std::fabs(   float((p2.x-p1.x)*(p1.y-contour[j].y)-  (p1.x-contour[j].x)*(p2.y-p1.y)))*inv_den;

    distSum[3]/=float(  idxSegments[0]+  (contour.size()-idxSegments[3]));
    //now, get the maximum
    /*    for (int i=0;i<4;i++)
            cout<<"DD="<<distSum[i]<<endl;*/
    //check the two combinations to see the one with higher error
    if ( distSum[0]+distSum[2]> distSum[1]+distSum[3])
        return 0;
    else return 1;
}

void setPointIntoImage(cv::Point2f &p,cv::Size s) {
    if (p.x<0) p.x=0;
    else if (p.x>=s.width )p.x=s.width-1;
    if (p.y<0)p.y=0;
    else if (p.y>=s.height)p.y=s.height-1;

}

void setPointIntoImage(cv::Point  &p,cv::Size s) {
    if (p.x<0) p.x=0;
    else if (p.x>=s.width )p.x=s.width-1;
    if (p.y<0)p.y=0;
    else if (p.y>=s.height)p.y=s.height-1;

}
/************************************
 *
 *
 *
 *
 ************************************/
bool MarkerDetector::warp_cylinder ( Mat &in,Mat &out,Size size, MarkerCandidate& mcand )
{
    const vector<Point2f> corners(mcand.corners,mcand.corners+4);
    const Point* contourPoints=_buffers->contourFinder.points.data()+mcand.contour.offset;
    const vector<Point> contour(contourPoints,contourPoints+mcand.contour.size);
    //find the 4 different segments of the contour
    vector<int> idxSegments;
    findCornerPointsInContour(corners,contour,idxSegments);
    //let us rearrange the points so that the first corner is the one whith smaller idx
    int minIdx=0;
    for (int i=1;i<4;i++)
        if (idxSegments[i] <idxSegments[minIdx]) minIdx=i;
    //now, rotate the points to be in this order
    std::rotate(idxSegments.begin(),idxSegments.begin()+minIdx,idxSegments.end());
    std::rotate(mcand.corners,mcand.corners+minIdx,mcand.corners+4);

//     cout<<"idxSegments="<<idxSegments[0]<< " "<<idxSegments[1]<< " "<<idxSegments[2]<<" "<<idxSegments[3]<<endl;
    //now, determine the sides that are deformated by cylinder perspective
    int defrmdSide=findDeformedSidesIdx(contour,idxSegments);
//     cout<<"Def="<<defrmdSide<<endl;

    //instead of removing perspective distortion  of the rectangular region
    //given by the rectangle, we enlarge it a bit to include the deformed parts
    Point2f enlargedRegion[4];
    if (defrmdSide==0) {
        enlargedRegion[0]=mcand.corners[0]+(mcand.corners[3]-mcand.corners[0])*1.2;
        enlargedRegion[1]=mcand.corners[1]+(mcand.corners[2]-mcand.corners[1])*1.2;
        enlargedRegion[2]=mcand.corners[2]+(mcand.corners[1]-mcand.corners[2])*1.2;
        enlargedRegion[3]=mcand.corners[3]+(mcand.corners[0]-mcand.corners[3])*1.2;
    }
    else {
        enlargedRegion[0]=mcand.corners[0]+(mcand.corners[1]-mcand.corners[0])*1.2;
        enlargedRegion[1]=mcand.corners[1]+(mcand.corners[0]-mcand.corners[1])*1.2;
        enlargedRegion[2]=mcand.corners[2]+(mcand.corners[3]-mcand.corners[2])*1.2;
        enlargedRegion[3]=mcand.corners[3]+(mcand.corners[2]-mcand.corners[3])*1.2;
    }
    for (size_t i=0;i<4;i++)
        setPointIntoImage(enlargedRegion[i],in.size());

    /*
        cv::Scalar colors[4]={cv::Scalar(0,0,255),cv::Scalar(255,0,0),cv::Scalar(0,255,0),cv::Scalar(111,111,0)};
        for (int i=0;i<4;i++) {
            cv::rectangle(_ssImC,contour[idxSegments[i]]-cv::Point(2,2),contour[idxSegments[i]]+cv::Point(2,2),colors[i],-1 );
            cv::rectangle(_ssImC,enlargedRegion[i]-cv::Point2f(2,2),enlargedRegion[i]+cv::Point2f(2,2),colors[i],-1 );

        }*/
//     cv::imshow("imC",_ssImC);


    //calculate the max distance from each contour point the line of the corresponding segment it belongs to
//     calculate
//      cv::waitKey(0);
    //check that the region is into image limits
    //obtain the perspective transform
    Point2f  pointsRes[4];

    cv::Size enlargedSize=size;
    enlargedSize.width+=2*enlargedSize.width*0.2;
    pointsRes[0]= ( Point2f ( 0,0 ) );
    pointsRes[1]= Point2f ( enlargedSize.width-1,0 );
    pointsRes[2]= Point2f ( enlargedSize.width-1,enlargedSize.height-1 );
    pointsRes[3]= Point2f ( 0,enlargedSize.height-1 );
    //rotate to ensure that deformed sides are in the horizontal axis when warping
    if (defrmdSide==0) rotate(pointsRes,pointsRes+1,pointsRes+4);
    cv::Mat imAux,imAux2(enlargedSize,CV_8UC1);
    Mat M=getPerspectiveTransform ( enlargedRegion,pointsRes );
    cv::warpPerspective ( in, imAux,  M, enlargedSize,cv::INTER_NEAREST);

    //now, transform all points to the new image
    vector<cv::Point> pointsCO(contour.size());
    assert(M.type()==CV_64F);
    assert(M.cols==3 && M.rows==3);
//     cout<<M<<endl;
    double *mptr=M.ptr<double>(0);
    imAux2.setTo(cv::Scalar::all(0));


    for (size_t i=0;i<contour.size();i++) {
        float inX=contour[i].x;
        float inY=contour[i].y;
        float w= inX * mptr[6]+inY * mptr[7]+mptr[8];
        cv::Point2f pres;
        pointsCO[i].x=( (inX * mptr[0]+inY* mptr[1]+mptr[2])/w)+0.5;
        pointsCO[i].y=( (inX * mptr[3]+inY* mptr[4]+mptr[5])/w)+0.5;
        //make integers
        setPointIntoImage(pointsCO[i],imAux.size());//ensure points are into image limits
// 	cout<<"p="<<pointsCO[i]<<" "<<imAux.size().width<<" "<<imAux.size().height<<endl;
        imAux2.at<uchar>(pointsCO[i].y,pointsCO[i].x)=255;
        if (pointsCO[i].y>0)
            imAux2.at<uchar>(pointsCO[i].y-1,pointsCO[i].x)=255;
        if (pointsCO[i].y<imAux2.rows-1 )
            imAux2.at<uchar>(pointsCO[i].y+1,pointsCO[i].x)=255;
    }

    cv::Mat outIm(enlargedSize,CV_8UC1);
    outIm.setTo(cv::Scalar::all(0));
    //now, scan in lines to determine the required displacement
    for (int y=0;y<imAux2.rows;y++) {
        uchar *_offInfo=imAux2.ptr<uchar>(y);
        int start=-1,end=-1;
        //determine the start and end of markerd regions
        for (int x=0;x<imAux.cols;x++) {
            if (_offInfo[x]) {
                if (start==-1) start=x;
                else end=x;
            }
        }
//       cout<<"S="<<start<<" "<<end<<" "<<end-start<<" "<<(size.width>>1)<<endl;
        //check that the size is big enough and
        assert(start!=-1 && end!=-1 && (end-start)> size.width>>1);
        uchar *In_image=imAux.ptr<uchar>(y);
        uchar *Out_image=outIm.ptr<uchar>(y);
        memcpy(Out_image,In_image+start,imAux.cols-start );
    }


    //get the central region with the size specified
    cv::Mat centerReg=outIm(cv::Range::all(),cv::Range(0,size.width));
    out=centerReg.clone();
    //draw them
//     cv::imshow("out2",out);
//     cv::imshow("imm",imAux2);
//     cv::waitKey(0);
return true;
}
/************************************
 *
 *
 *
 *
 ************************************/
bool MarkerDetector::isInto ( Mat &contour,vector<Point2f> &b )
{

    for ( unsigned int i=0;i<b.size();i++ )
        if ( pointPolygonTest ( contour,b[i],false ) >0 ) return true;
    return false;
}
/************************************
 *
 *
 *
 *
 ************************************/
int MarkerDetector:: perimeter ( vector<Point2f> &a )
{
    return perimeter ( a.data(),a.size() );
}

int MarkerDetector:: perimeter ( const Point2f *a,size_t numCorners )
{
    int sum=0;
    for ( size_t i=0;i<numCorners;i++ )
    {
        size_t i2= ( i+1 ) %numCorners;
        sum+= sqrt ( ( a[i].x-a[i2].x ) * ( a[i].x-a[i2].x ) + ( a[i].y-a[i2].y ) * ( a[i].y-a[i2].y ) ) ;
    }
    return sum;
}


/**
 *
 *
 */
void MarkerDetector::findBestCornerInRegion_harris ( const cv::Mat  & grey,vector<cv::Point2f> &  Corners,int blockSize )
{
    SubPixelCorner Subp;
    Subp.RefineCorner(grey,Corners);
}


namespace
{

//Least-squares fit of a line to integer points. The sums are exact.
class LineFit
{
    int64_t n=0,sumX=0,sumY=0,sumXX=0,sumYY=0,sumXY=0;
    int minX=INT_MAX,maxX=INT_MIN,minY=INT_MAX,maxY=INT_MIN;

public:
    void addPoint ( Point p );
    //Stores the line's A,B,C with Ax+By+C=0. Returns false if the points don't determine a line.
    bool getLine ( Point3d &line ) const;
};

void LineFit::addPoint ( Point p )
{
    n++;
    sumX+=p.x;
    sumY+=p.y;
    sumXX+= ( int64_t ) p.x*p.x;
    sumYY+= ( int64_t ) p.y*p.y;
    sumXY+= ( int64_t ) p.x*p.y;
    minX=std::min ( minX,p.x );
    maxX=std::max ( maxX,p.x );
    minY=std::min ( minY,p.y );
    maxY=std::max ( maxY,p.y );
}

bool LineFit::getLine ( Point3d &line ) const
{
    if ( n==0 )
        return false;
    //y=Ax+C for a line closer to horizontal, otherwise x=By+C
    const bool isHorizontal=maxX-minX>maxY-minY;
    const int64_t denominator=isHorizontal ? n*sumXX-sumX*sumX : n*sumYY-sumY*sumY;
    if ( denominator==0 )
        return false;
    const double slope=double ( n*sumXY-sumX*sumY ) /double ( denominator );
    if ( isHorizontal )
        line=Point3d ( slope,-1,( double ( sumY )-slope*double ( sumX ) ) /double ( n ) );
    else
        line=Point3d ( -1,slope,( double ( sumX )-slope*double ( sumY ) ) /double ( n ) );
    return true;
}

} // namespace

/**
 *
 *
 */
void MarkerDetector::refineCandidateLines(MarkerDetector::MarkerCandidate& candidate)
{
      const Point* contour=_buffers->contourFinder.points.data()+candidate.contour.offset;
      const int contourSize=candidate.contour.size;
      // search corners on the contour vector
      int cornerIndex[4]={0,0,0,0};
      for(int j=0; j<contourSize; j++) {
        for(int k=0; k<4; k++) {
          if(contour[j].x==candidate.corners[k].x && contour[j].y==candidate.corners[k].y) {
            cornerIndex[k] = j;
          }
        }
      }

      // contour pixel in inverse order or not?
      bool inverse;
      if( (cornerIndex[1] > cornerIndex[0]) && (cornerIndex[2]>cornerIndex[1] || cornerIndex[2]<cornerIndex[0]) )
        inverse = false;
      else if( cornerIndex[2]>cornerIndex[1] && cornerIndex[2]<cornerIndex[0] )
        inverse = false;
      else inverse = true;


      // fit a line to the pixels of each side of the marker
      int inc = 1;
      if(inverse) inc = -1;

      Point3d lines[4];
      bool hasLine[4];
      for(int l=0; l<4; l++) {
        const int lastIndex=cornerIndex[(l+1)%4];
        LineFit fit;
        for(int j=cornerIndex[l]; j!=lastIndex; j+=inc) {
          if(j==contourSize && !inverse) j=0;
          else if(j==0 && inverse) j=contourSize-1;
          fit.addPoint(contour[j]);
          if(j==lastIndex) break; // this has to be added because of the previous ifs
        }
        hasLine[l]=fit.getLine(lines[l]);
      }

      // move each corner to the cross point of its two sides
      for(int i=0; i<4; i++) {
        const int previous=(i+3)%4;
        const Point3d &a=lines[previous],&b=lines[i];
        const double determinant=a.x*b.y-b.x*a.y;
        if(hasLine[previous] && hasLine[i] && determinant!=0)
          candidate.corners[i]=Point2f((a.y*b.z-b.y*a.z)/determinant,(a.z*b.x-b.z*a.x)/determinant);
      }
}

/************************************
 *
 *
 *
 *
 ************************************/
void MarkerDetector::drawAllContours ( Mat input, std::vector<std::vector<cv::Point> > &contours )
{
    drawContours ( input,  contours, -1,Scalar ( 255,0,255 ) );
}

/************************************
 *
 *
 *
 *
 ************************************/
void MarkerDetector:: drawContour ( Mat &in,vector<Point>  &contour,Scalar color )
{
    for ( unsigned int i=0;i<contour.size();i++ )
    {
        cv::rectangle ( in,contour[i],contour[i],color );
    }
}

void  MarkerDetector:: drawApproxCurve ( Mat &in,vector<Point>  &contour,Scalar color )
{
    for ( unsigned int i=0;i<contour.size();i++ )
    {
        cv::line ( in,contour[i],contour[ ( i+1 ) %contour.size() ],color );
    }
}
/************************************
 *
 *
 *
 *
 ************************************/

void MarkerDetector::draw ( Mat out,const vector<Marker> &markers )
{
    for ( unsigned int i=0;i<markers.size();i++ )
    {
        cv::line ( out,markers[i][0],markers[i][1],cv::Scalar ( 255,0,0 ),2 );
        cv::line ( out,markers[i][1],markers[i][2],cv::Scalar ( 255,0,0 ),2 );
        cv::line ( out,markers[i][2],markers[i][3],cv::Scalar ( 255,0,0 ),2 );
        cv::line ( out,markers[i][3],markers[i][0],cv::Scalar ( 255,0,0 ),2 );
    }
}
/* Attempt to make it faster than in opencv. I could not :( Maybe trying with SSE3...
void MarkerDetector::warpPerspective(const cv::Mat &in,cv::Mat & out, const cv::Mat & M,cv::Size size)
{
   //inverse the matrix
   out.create(size,in.type());
   //convert to float to speed up operations
   const double *m=M.ptr<double>(0);
   float mf[9];
   mf[0]=m[0];mf[1]=m[1];mf[2]=m[2];
   mf[3]=m[3];mf[4]=m[4];mf[5]=m[5];
   mf[6]=m[6];mf[7]=m[7];mf[8]=m[8];

   for(int y=0;y<out.rows;y++){
     uchar *_ptrout=out.ptr<uchar>(y);
     for(int x=0;x<out.cols;x++){
   //get the x,y position
   float den=1./(x*mf[6]+y*mf[7]+mf[8]);
   float ox= (x*mf[0]+y*mf[1]+mf[2])*den;
   float oy= (x*mf[3]+y*mf[4]+mf[5])*den;
   _ptrout[x]=in.at<uchar>(oy,ox);
     }
   }
}
*/

/************************************
 *
 *
 *
 *
 ************************************/

void MarkerDetector::glGetProjectionMatrix ( CameraParameters &  CamMatrix,cv::Size orgImgSize, cv::Size size,double proj_matrix[16],double gnear,double gfar,bool invert )
{
    cerr<<"MarkerDetector::glGetProjectionMatrix . This a deprecated function. Use CameraParameters::glGetProjectionMatrix instead. "<<__FILE__<<" "<<__LINE__<<endl;
    CamMatrix.glGetProjectionMatrix ( orgImgSize,size,proj_matrix,gnear,gfar,invert );
}

/************************************
*
*
*
*
************************************/

void MarkerDetector::setMinMaxSize(float min ,float max )
{
    if (min > 1) min = 1;
    if (min <= 0) min = 1e-4;
    if (max > 1) max = 1;
    if (max <= 0) max = 1e-4;
    if (max < min) min = max;
    _minSize=min;
    _maxSize=max;
}

};

